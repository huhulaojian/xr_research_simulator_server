"""Pause/A-resume admission through the existing simulator RPC and ROS paths."""
import asyncio
import json
import time
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

from simulator_server.generated import research_simulation_pb2 as simulation
from simulator_server.main import _build_components
from simulator_server.ros.bridge import RosBridge
from simulator_server.services import ResearchSimulationServicer


@pytest.fixture
def recovery():
    components = _build_components(SimpleNamespace(config='configs/simulator_server.yaml'))
    engine = components.engine
    asyncio.run(engine.load_task('CASBOT_02_7DA', 'push_t'))
    asyncio.run(engine.reset_trial({'task_type': 'push_t', 'trial_id': 'recovery'}, 0))
    engine.set_teleoperation_enabled(True)
    asyncio.run(engine.start_trial('recovery'))
    engine._step_locked()
    bridge = RosBridge(components.config.ros, components.command_buffer, engine)
    service = ResearchSimulationServicer(components.config, engine)
    yield engine, bridge, service
    components.runtime.physics.free()


def pause(service, paused):
    return asyncio.run(service.SetTrialPaused(
        simulation.SetTrialPausedRequest(trial_id='recovery', paused=paused), None))


def publish(engine, bridge, positions, path='fake_joints'):
    message = SimpleNamespace(name=engine.command_buffer.control_joint_names, position=positions)
    if path == 'fake_joints':
        bridge._handle_fake_joint_data(message)
    else:
        bridge._handle_joint_data(message)


@pytest.mark.parametrize('path', ['fake_joints', 'joint_base'])
def test_pause_reanchors_large_following_error_and_resume_requires_new_admission(recovery, path):
    engine, bridge, service = recovery
    physics = engine.runtime.physics
    held = engine.command_buffer.snapshot().target_positions.copy()
    index = engine.command_buffer.control_joint_names.index('right_elbow_pitch_joint')
    old_target = held.copy()
    # Reproduce a command/measurement divergence without moving the real physics
    # checkpoint. Every individual producer step still satisfies the jump guard.
    for _ in range(3):
        old_target[index] += .2
        publish(engine, bridge, old_target.copy(), path)
    assert engine.command_buffer.snapshot().target_positions[index] - held[index] == pytest.approx(.6)
    before_positions = physics.data.qpos.copy()
    before_velocities = physics.data.qvel.copy()
    before_time = physics.data.time
    measured_hold = [physics.named.data.qpos[name].item()
                     for name in engine.command_buffer.control_joint_names]

    assert pause(service, True).ack.ok
    anchored = engine.command_buffer.snapshot()
    np.testing.assert_allclose(anchored.target_positions, measured_hold)
    assert anchored.teleoperation_enabled
    assert anchored.last_received_monotonic is None
    np.testing.assert_array_equal(physics.data.qpos, before_positions)
    np.testing.assert_array_equal(physics.data.qvel, before_velocities)
    assert physics.data.time == before_time
    assert not pause(service, False).ack.ok
    assert engine.active_task.is_paused

    # A's acquisition hold is now close to the measured anchor, not the stale
    # pre-protection target. Both ROS transports must admit it normally.
    publish(engine, bridge, held.copy(), path)
    assert engine.command_buffer.snapshot().last_reject_reason == ''
    assert pause(service, False).ack.ok
    assert not engine.active_task.is_paused
    moving = held.copy()
    moving[index] += .1
    publish(engine, bridge, moving, path)
    assert engine.command_buffer.snapshot().target_positions == moving

    excessive = moving.copy()
    excessive[index] += .251
    publish(engine, bridge, excessive, path)
    snapshot = engine.command_buffer.snapshot()
    assert snapshot.target_positions == moving
    assert 'target jump' in snapshot.last_reject_reason
    engine._step_locked()
    assert engine.latest_frame.task_payload['command_admission']['state'] == 'rejected'


def test_rejected_or_stale_resume_evidence_keeps_trial_clock_paused(recovery):
    engine, bridge, service = recovery
    assert pause(service, True).ack.ok
    held = engine.command_buffer.snapshot().target_positions.copy()
    publish(engine, bridge, held)
    excessive = held.copy()
    excessive[0] += .251
    publish(engine, bridge, excessive)
    response = pause(service, False)
    assert not response.ack.ok
    assert 'rejected' in response.ack.message
    assert 'target jump' in response.ack.message
    assert engine.active_task.is_paused

    engine.command_buffer.submit(engine.command_buffer.control_joint_names, held,
                                 now=time.monotonic() - 1)
    response = pause(service, False)
    assert not response.ack.ok
    assert 'stale' in response.ack.message
    assert engine.active_task.is_paused
    publish(engine, bridge, held)
    assert pause(service, False).ack.ok


def test_duplicate_pause_preserves_new_admission_and_does_not_reanchor_again(recovery):
    engine, bridge, service = recovery
    assert pause(service, True).ack.ok
    moving = engine.command_buffer.snapshot().target_positions.copy()
    moving[0] += .1
    publish(engine, bridge, moving)
    admitted_at = engine.command_buffer.snapshot().last_received_monotonic
    assert pause(service, True).ack.ok
    assert engine.command_buffer.snapshot().last_received_monotonic == admitted_at
    assert engine.command_buffer.snapshot().target_positions == moving
    assert pause(service, False).ack.ok
    assert pause(service, False).ack.ok


@pytest.mark.parametrize('malformed', ['length', 'duplicate_base', 'nonfinite_base'])
def test_malformed_wire_frame_does_not_confirm_recovery_using_older_evidence(recovery, malformed):
    engine, bridge, service = recovery
    assert pause(service, True).ack.ok
    held = engine.command_buffer.snapshot().target_positions.copy()
    publish(engine, bridge, held)
    names = engine.command_buffer.control_joint_names.copy()
    positions = held.copy()
    if malformed == 'length':
        positions.pop()
    elif malformed == 'duplicate_base':
        names += ['linear', 'linear']
        positions += [0., 0.]
    else:
        names += ['linear']
        positions += [float('nan')]
    bridge._handle_fake_joint_data(SimpleNamespace(name=names, position=positions))
    response = pause(service, False)
    assert not response.ack.ok
    assert 'rejected' in response.ack.message
    assert engine.active_task.is_paused
    assert engine.command_buffer.snapshot().target_positions == held
    publish(engine, bridge, held)
    assert pause(service, False).ack.ok


def test_disabled_mode_cannot_confirm_resume(recovery):
    engine, _, service = recovery
    assert pause(service, True).ack.ok
    engine.set_teleoperation_enabled(False)
    response = pause(service, False)
    assert not response.ack.ok
    assert 'disabled' in response.ack.message
    assert engine.active_task.is_paused


def test_collision_checkpoint_recovers_with_measured_hold_and_moves_away(recovery):
    """Use the real wrist/table obstruction captured in the affected trial."""
    engine, bridge, service = recovery
    physics = engine.runtime.physics
    checkpoint = json.loads((Path(__file__).parent / 'fixtures/wrist_table_recovery.json').read_text())
    engine.set_teleoperation_enabled(False)
    for name, position, velocity in zip(checkpoint['joint_names'], checkpoint['positions'],
                                        checkpoint['velocities'], strict=True):
        physics.named.data.qpos[name] = position
        physics.named.data.qvel[name] = velocity
    model = physics.model
    for item in checkpoint['object_poses']:
        body_name = next(obj['body_name'] for obj in engine.active_task.object_configs()
                         if obj['object_id'] == item['object_id'])
        body = model.name2id(body_name, 'body')
        if model.body_jntnum[body] and model.jnt_type[model.body_jntadr[body]] == 0:
            address = model.jnt_qposadr[model.body_jntadr[body]]
            physics.data.qpos[address:address + 3] = [item['pose']['position'].get(axis, 0) for axis in 'xyz']
            physics.data.qpos[address + 3:address + 7] = [item['pose']['rotation'].get(axis, 0) for axis in 'wxyz']
    physics.forward()
    assert any({model.id2name(int(model.geom_bodyid[contact.geom1]), 'body'),
                model.id2name(int(model.geom_bodyid[contact.geom2]), 'body')}
               == {'right_wrist_roll_link', 'table'} and contact.dist <= 0
               for contact in physics.data.contact)
    engine.set_teleoperation_enabled(True)
    names = engine.command_buffer.control_joint_names
    index = names.index('right_elbow_pitch_joint')
    current = engine.command_buffer.snapshot().target_positions.copy()
    recorded = dict(zip(checkpoint['command_names'], checkpoint['command_positions'], strict=True))
    previous = [recorded[name] for name in names]
    steps = int(np.ceil(max(abs(new - old) for new, old in zip(previous, current)) / .2))
    for step in range(1, steps + 1):
        publish(engine, bridge, [old + (new - old) * step / steps
                                for old, new in zip(current, previous)])
    assert previous[index] - current[index] > .5
    assert pause(service, True).ack.ok
    before_hold = physics.data.qpos.copy()
    for _ in range(200):
        engine._step_locked()
    assert engine.latest_frame.task_payload['paused']
    assert engine.latest_frame.task_payload['elapsed_seconds'] < .01
    # Emulate A's fresh measured acquisition hold after a one-second wait.
    measured = engine.latest_frame.robot
    positions = dict(zip(measured.joint_names, measured.qpos))
    hold = [positions[name] for name in names]
    publish(engine, bridge, hold)
    assert pause(service, False).ack.ok
    target = hold.copy()
    target[index] -= .1
    publish(engine, bridge, target)
    for _ in range(100):
        engine._step_locked()
    assert not engine.active_task.is_paused
    assert engine.latest_frame.task_payload['command_admission']['state'] == 'accepted'
    assert engine.latest_frame.task_payload['elapsed_seconds'] > .4
    assert np.isfinite(physics.data.qpos).all()
    assert physics.data.qpos.shape == before_hold.shape
    assert physics.named.data.qpos['right_elbow_pitch_joint'] < hold[index] - .03
