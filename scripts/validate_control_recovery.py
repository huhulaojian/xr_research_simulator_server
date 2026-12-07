"""Isolated real ROS/gRPC collision recovery check; no headset input is injected.

Run through scripts/macos_env.sh with an unused ROS_DOMAIN_ID (not 73). The
synthetic A-equivalent sequence follows HTC's existing resume RPC order. This
does not claim a physical headset/button acceptance test.
"""
import argparse
import asyncio
import hashlib
import json
import os
import sys
import time
from pathlib import Path
from types import SimpleNamespace

import grpc
import numpy as np
import rclpy
from sensor_msgs.msg import JointState

REPOSITORY = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPOSITORY / 'src'))
sys.path.insert(0, str(REPOSITORY.parent / 'xr_teleop_server_lite'))
from teleop.tracking_monitor import TrackingMonitor
from simulator_server.generated import research_simulation_pb2 as simulation
from simulator_server.generated import research_simulation_pb2_grpc as simulation_rpc
from simulator_server.main import _build_components
from simulator_server.ros.bridge import RosBridge
from simulator_server.services import ResearchSimulationServicer


async def validate(output):
    domain = int(os.environ.get('ROS_DOMAIN_ID', '73'))
    if domain == 73:
        raise RuntimeError('Use an isolated ROS_DOMAIN_ID; 73 is the headset research domain')
    components = _build_components(SimpleNamespace(config=str(REPOSITORY / 'configs/simulator_server.yaml')))
    engine = components.engine
    await engine.load_task('CASBOT_02_7DA', 'push_t')
    await engine.reset_trial({'task_type': 'push_t', 'trial_id': 'isolated-recovery'}, 0)
    physics = components.runtime.physics
    checkpoint_path = REPOSITORY / 'tests/fixtures/wrist_table_recovery.json'
    checkpoint = json.loads(checkpoint_path.read_text())
    for name, position, velocity in zip(checkpoint['joint_names'], checkpoint['positions'],
                                        checkpoint['velocities'], strict=True):
        physics.named.data.qpos[name] = position
        physics.named.data.qvel[name] = velocity
    for item in checkpoint['object_poses']:
        body_name = next(obj['body_name'] for obj in engine.active_task.object_configs()
                         if obj['object_id'] == item['object_id'])
        body = physics.model.name2id(body_name, 'body')
        if physics.model.body_jntnum[body] and physics.model.jnt_type[physics.model.body_jntadr[body]] == 0:
            address = physics.model.jnt_qposadr[physics.model.body_jntadr[body]]
            physics.data.qpos[address:address + 3] = [item['pose']['position'].get(axis, 0) for axis in 'xyz']
            physics.data.qpos[address + 3:address + 7] = [item['pose']['rotation'].get(axis, 0) for axis in 'wxyz']
    physics.forward()
    engine.set_teleoperation_enabled(True)
    await engine.start_trial('isolated-recovery')
    bridge = RosBridge(components.config.ros, components.command_buffer, engine)
    bridge.start()
    node = rclpy.create_node('isolated_control_recovery_validation')
    publisher = node.create_publisher(JointState, components.config.ros.fake_joint_data_topic, 10)
    server = grpc.aio.server()
    simulation_rpc.add_ResearchSimulationServiceServicer_to_server(
        ResearchSimulationServicer(components.config, engine), server)
    port = server.add_insecure_port('127.0.0.1:0')
    await server.start()
    await engine.start()
    channel = grpc.aio.insecure_channel(f'127.0.0.1:{port}')
    client = simulation_rpc.ResearchSimulationServiceStub(channel)
    names = engine.command_buffer.control_joint_names
    elbow = names.index('right_elbow_pitch_joint')

    def publish(positions):
        message = JointState()
        message.header.stamp = node.get_clock().now().to_msg()
        message.name = names
        message.position = list(positions)
        publisher.publish(message)

    async def state():
        stream = client.StreamSimulationState(simulation.StateStreamRequest(
            client_id='isolated-validation', trial_id='isolated-recovery',
            target_rate_hz=60, include_robot=True, include_objects=True), timeout=3)
        try:
            return await stream.read()
        finally:
            stream.cancel()

    async def clock(paused):
        return await client.SetTrialPaused(simulation.SetTrialPausedRequest(
            client_id='isolated-validation', trial_id='isolated-recovery', paused=paused), timeout=3)

    def measured(frame):
        values = dict(zip(frame.robot.joint_names, frame.robot.qpos))
        return [values[name] for name in names]

    async def send_for(positions, seconds):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            publish(positions)
            await asyncio.sleep(.01)

    try:
        deadline = time.monotonic() + 5
        while publisher.get_subscription_count() == 0:
            if time.monotonic() > deadline:
                raise TimeoutError('ROS command subscription discovery failed')
            await asyncio.sleep(.02)
        initial = engine.command_buffer.snapshot().target_positions.copy()
        recorded = dict(zip(checkpoint['command_names'], checkpoint['command_positions']))
        obstructed = [recorded[name] for name in names]
        steps = int(np.ceil(max(abs(new - old) for new, old in zip(obstructed, initial)) / .15))
        for index in range(1, steps + 1):
            await send_for([old + (new - old) * index / steps
                            for old, new in zip(initial, obstructed)], .03)
        monitor = TrackingMonitor()
        deadline = time.monotonic() + 3
        protection = None
        while time.monotonic() < deadline:
            publish(obstructed)
            frame = await state()
            positions = measured(frame)
            tracking = monitor.update(dict(zip(names, positions)), dict(zip(names, obstructed)),
                                      now=time.monotonic())
            if tracking.release_required:
                protection = dict(tracking.critical_errors)
                break
            await asyncio.sleep(.01)
        assert protection and 'right_elbow_pitch_joint' in protection, protection
        assert (await clock(True)).ack.ok
        rejected_resume = await clock(False)
        assert not rejected_resume.ack.ok
        before = json.loads((await state()).task_metrics.payload_json)
        await asyncio.sleep(.6)
        waiting = json.loads((await state()).task_metrics.payload_json)
        assert waiting['paused'] and waiting['elapsed_seconds'] == before['elapsed_seconds']

        # Equivalent backend sequence for A: measured acquisition holds, then
        # SetTrialPaused(false) after control has reacquired. Real ROS admission
        # and real gRPC acknowledgements are used, without synthesizing HTC input.
        started = time.monotonic()
        hold = measured(await state())
        await send_for(hold, .12)
        response = await clock(False)
        assert response.ack.ok, response.ack.message
        resumed_in = time.monotonic() - started
        away = hold.copy()
        away[elbow] -= .1
        await send_for(away, .6)
        moved = await state()
        actual = measured(moved)
        admission = json.loads(moved.task_metrics.payload_json)['command_admission']
        assert admission['state'] == 'accepted', admission
        assert actual[elbow] < hold[elbow] - .03, (actual[elbow], hold[elbow])
        last_accepted = engine.command_buffer.snapshot().target_positions.copy()
        excessive = away.copy()
        excessive[elbow] += .5
        await send_for(excessive, .06)
        rejected = engine.command_buffer.snapshot()
        assert rejected.target_positions == last_accepted
        assert 'target jump' in rejected.last_reject_reason
        await send_for(away, .04)
        result = {'passed': True, 'validation': 'isolated real ROS/gRPC, production tracking monitor, recorded collision checkpoint, synthetic A-equivalent RPC sequence',
                  'physical_htc_button_test': False, 'ros_domain_id': domain,
                  'critical_error_rad': protection, 'resume_without_admission_rejected': True,
                  'waiting_clock_frozen': True, 'resume_seconds_including_120ms_acquisition_hold': resumed_in,
                  'elbow_at_resume_rad': hold[elbow], 'elbow_after_move_away_rad': actual[elbow],
                  'max_target_jump_rad': components.config.control.max_target_jump,
                  'excessive_jump_rejected': True, 'last_reject_reason': rejected.last_reject_reason,
                  'checkpoint_sha256': hashlib.sha256(checkpoint_path.read_bytes()).hexdigest()}
        output.parent.mkdir(parents=True, exist_ok=True)
        output.write_text(json.dumps(result, indent=2) + '\n')
        print(json.dumps(result), flush=True)
    finally:
        await engine.stop_trial('isolated-recovery', 'validation_finished')
        await channel.close()
        await server.stop(0)
        await engine.stop()
        node.destroy_node()
        bridge.stop()
        physics.free()


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--output', type=Path, default=REPOSITORY / '.local/macos/control-recovery-20261125/validation.json')
    asyncio.run(validate(parser.parse_args().output))
