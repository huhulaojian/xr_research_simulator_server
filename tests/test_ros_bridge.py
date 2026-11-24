import asyncio
import sys
from dataclasses import replace
from types import ModuleType, SimpleNamespace

import numpy as np
import pytest

from simulator_server.config import load_config
from simulator_server.control.command_buffer import CommandBuffer
from simulator_server.core.engine import SimulationEngine
from simulator_server.proto_convert import robot_state_to_pb, scene_config_to_pb
from simulator_server.robots.robot_config import load_robot_config
from simulator_server.ros.bridge import RosBridge
from simulator_server.runtime.dm_control_runtime import DmControlRuntime


@pytest.fixture
def simulator():
    config = load_config("configs/simulator_server.yaml")
    joints = load_robot_config(config, config.default_robot_type).control_joint_names
    buffer = CommandBuffer(joints, max_target_jump=0.25, command_timeout_sec=0.25)
    runtime = DmControlRuntime(config)
    engine = SimulationEngine(config, runtime, buffer)
    return engine, RosBridge(config.ros, buffer, engine)


def _switch(bridge, enabled):
    return bridge._handle_switch_teleoperation(
        SimpleNamespace(data=enabled), SimpleNamespace(success=None, message="")
    )


@pytest.fixture(params=["joint_base", "fake_joints"])
def joint_command_handler(request):
    return (
        RosBridge._handle_joint_data
        if request.param == "joint_base"
        else RosBridge._handle_fake_joint_data
    )


def test_mode_entry_requires_loaded_physics_and_repeated_calls_preserve_targets(
    simulator, joint_command_handler
):
    engine, bridge = simulator
    assert not _switch(bridge, True).success
    assert not engine.command_buffer.snapshot().teleoperation_enabled

    asyncio.run(engine.load_task("CASBOT_02_7DA", "empty"))
    assert _switch(bridge, True).success
    snapshot = engine.command_buffer.snapshot()
    target = list(snapshot.target_positions)
    target[0] += 0.1
    joint_command_handler(bridge, SimpleNamespace(
        name=engine.command_buffer.control_joint_names, position=target
    ))
    assert engine.command_buffer.snapshot().target_positions == target
    assert _switch(bridge, True).success
    assert engine.command_buffer.snapshot().target_positions == target

    assert _switch(bridge, False).success
    joint_command_handler(bridge, SimpleNamespace(
        name=engine.command_buffer.control_joint_names, position=snapshot.target_positions
    ))
    assert engine.command_buffer.snapshot().target_positions == target


@pytest.mark.parametrize("reset_kind", ["load", "trial", "viewer"])
def test_scene_reset_clears_old_commands_and_seeds_measured_hold(simulator, reset_kind):
    engine, bridge = simulator
    asyncio.run(engine.load_task("CASBOT_02_7DA", "empty"))
    assert _switch(bridge, True).success
    target = list(engine.command_buffer.snapshot().target_positions)
    target[0] += 0.1
    assert engine.command_buffer.submit(engine.command_buffer.control_joint_names, target)

    def reset():
        if reset_kind == "load":
            return asyncio.run(engine.load_task("CASBOT_02_7DA", "empty"))
        if reset_kind == "trial":
            return asyncio.run(engine.reset_trial({"task_type": "empty"}, 12))
        return engine.reset_environment_sync()

    with pytest.raises(RuntimeError, match="Stop teleoperation"):
        reset()
    assert _switch(bridge, False).success
    reset()
    snapshot = engine.command_buffer.snapshot()
    state = engine.runtime.hold_current_position()
    assert snapshot.target_positions == state.qpos
    assert snapshot.target_positions != target
    assert snapshot.last_received_monotonic is None
    assert not snapshot.teleoperation_enabled
    np.testing.assert_allclose(
        engine.action_from_latest_command_sync(), engine.runtime.physics.data.ctrl
    )
    assert _switch(bridge, True).success


def test_status_repeats_entered_and_exited_mode(simulator, monkeypatch):
    engine, bridge = simulator
    messages = []
    # Message construction is independent from DDS; the live ROS smoke test
    # checks delivery and service confirmation with the teleop transport.
    std_msgs = ModuleType("std_msgs")
    std_msgs_msg = ModuleType("std_msgs.msg")
    std_msgs_msg.String = SimpleNamespace
    std_msgs.msg = std_msgs_msg
    monkeypatch.setitem(sys.modules, "std_msgs", std_msgs)
    monkeypatch.setitem(sys.modules, "std_msgs.msg", std_msgs_msg)
    bridge._motion_status_publisher = SimpleNamespace(publish=messages.append)
    bridge._publish_motion_status()
    assert messages[-1].data == "mode: IDLE"
    asyncio.run(engine.load_task("CASBOT_02_7DA", "empty"))
    assert _switch(bridge, True).success
    bridge._publish_motion_status()
    assert [message.data for message in messages[-2:]] == ["mode: UPPER_BODY_DEBUG"] * 2
    assert _switch(bridge, False).success
    assert messages[-1].data == "mode: IDLE"


@pytest.mark.parametrize("task_type", ["empty", "push_t", "pick_place", "insert_block"])
def test_waist_feedback_is_measured_and_does_not_change_control(
    simulator, monkeypatch, task_type, joint_command_handler
):
    engine, bridge = simulator
    scene = asyncio.run(engine.load_task("CASBOT_02_7DA", task_type))
    control_names = list(engine.command_buffer.control_joint_names)
    assert len(control_names) == 38
    assert "waist_yaw_joint" not in control_names
    feedback_names = control_names + ["waist_yaw_joint"]
    scene_message = scene_config_to_pb(scene)
    assert list(scene_message.robot_config.joint_names) == feedback_names
    assert len(scene_message.robot_config.joint_min) == 39
    assert len(scene_message.robot_config.joint_max) == 39
    assert _switch(bridge, True).success
    targets = list(engine.command_buffer.snapshot().target_positions)
    joint_command_handler(bridge, SimpleNamespace(name=control_names, position=targets))
    assert engine.command_buffer.snapshot().last_reject_reason == ""

    physics = engine.runtime.physics
    waist_id = physics.model.name2id("waist_yaw_joint", "joint")
    np.testing.assert_allclose(
        [scene_message.robot_config.joint_min[-1], scene_message.robot_config.joint_max[-1]],
        physics.model.jnt_range[waist_id],
    )
    qpos_addr = physics.model.jnt_qposadr[waist_id]
    qvel_addr = physics.model.jnt_dofadr[waist_id]
    physics.data.qpos[qpos_addr] = 0.3
    physics.data.qvel[qvel_addr] = -0.1
    physics.forward()
    engine._step_locked()
    state = engine.get_latest_frame_sync().robot
    assert state.joint_names == feedback_names
    assert len(state.qpos) == len(state.qvel) == 39
    assert state.qpos[-1] == physics.data.qpos[qpos_addr]
    assert state.qvel[-1] == physics.data.qvel[qvel_addr]
    assert state.qpos[-1] != 0.0
    assert state.qvel[-1] != 0.0

    sensor_msgs = ModuleType("sensor_msgs")
    sensor_msgs_msg = ModuleType("sensor_msgs.msg")
    sensor_msgs_msg.JointState = lambda: SimpleNamespace(header=SimpleNamespace())
    sensor_msgs.msg = sensor_msgs_msg
    monkeypatch.setitem(sys.modules, "sensor_msgs", sensor_msgs)
    monkeypatch.setitem(sys.modules, "sensor_msgs.msg", sensor_msgs_msg)
    messages = []
    bridge._joint_state_publisher = SimpleNamespace(publish=messages.append)
    bridge._node = SimpleNamespace(
        get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(to_msg=lambda: "stamp"))
    )
    bridge._publish_joint_states()
    message = messages[-1]
    assert message.name == state.joint_names
    assert message.position == state.qpos
    assert message.velocity == state.qvel
    pb_state = robot_state_to_pb(state)
    assert list(pb_state.joint_names) == list(scene_message.robot_config.joint_names)
    assert list(pb_state.joint_names) == state.joint_names
    np.testing.assert_allclose(pb_state.qpos, state.qpos)
    np.testing.assert_allclose(pb_state.qvel, state.qvel)

    assert _switch(bridge, False).success
    reset_scene = asyncio.run(engine.reset_trial({"task_type": task_type}, 12))
    assert scene_config_to_pb(reset_scene).robot_config == scene_message.robot_config
    assert len(engine.runtime.hold_current_position().qpos) == 38
    assert engine.command_buffer.control_joint_names == control_names
    engine._step_locked()
    reset_state = robot_state_to_pb(engine.get_latest_frame_sync().robot)
    assert list(reset_state.joint_names) == feedback_names
    assert len(reset_state.qpos) == len(reset_state.qvel) == 39
    assert _switch(bridge, True).success


def test_placeholder_scene_includes_additional_feedback_configuration(simulator):
    engine, _ = simulator
    scene = engine.runtime._build_placeholder_scene_config("CASBOT_02_7DA", "empty", {})
    assert scene.robot_config.joint_names == (
        engine.command_buffer.control_joint_names + ["waist_yaw_joint"]
    )
    assert len(scene.robot_config.joint_min) == len(scene.robot_config.joint_max) == 39


@pytest.mark.parametrize("base_names", [
    ["linear_x", "linear_y", "angular"],
    ["linear", "linear_y", "angular", "linear_scale", "angular_scale"],
])
def test_fake_joint_wire_commands_accept_current_and_legacy_base_names(simulator, base_names):
    engine, bridge = simulator
    asyncio.run(engine.load_task("CASBOT_02_7DA", "empty"))
    assert _switch(bridge, True).success
    targets = list(engine.command_buffer.snapshot().target_positions)
    targets[0] += 0.1
    bridge._handle_fake_joint_data(SimpleNamespace(
        name=engine.command_buffer.control_joint_names + base_names,
        position=targets + [0.0] * len(base_names),
    ))
    snapshot = engine.command_buffer.snapshot()
    assert snapshot.last_reject_reason == ""
    assert snapshot.target_positions == targets
    assert snapshot.last_received_monotonic is not None


def test_fake_joint_commands_strip_only_configured_base_channels(simulator):
    engine, bridge = simulator
    asyncio.run(engine.load_task("CASBOT_02_7DA", "empty"))
    assert _switch(bridge, True).success
    control_names = engine.command_buffer.control_joint_names
    targets = list(engine.command_buffer.snapshot().target_positions)
    targets[0] += 0.1
    base_names = list(bridge.config.fake_base_joint_names)
    bridge._handle_fake_joint_data(SimpleNamespace(
        name=base_names + control_names[::-1],
        position=[0.5] * len(base_names) + targets[::-1],
    ))
    snapshot = engine.command_buffer.snapshot()
    assert snapshot.target_positions == targets
    assert snapshot.last_reject_reason == ""
    assert snapshot.last_received_monotonic is not None
    assert engine.command_buffer.snapshot(
        now=snapshot.last_received_monotonic + 1.0
    ).stale

    # The UpperJointData path must still reject pseudo-joints.
    bridge._handle_joint_data(SimpleNamespace(
        name=control_names + ["linear"], position=targets + [0.0]
    ))
    assert "unknown joint" in engine.command_buffer.snapshot().last_reject_reason
    assert _switch(bridge, False).success
    bridge._handle_fake_joint_data(SimpleNamespace(name=control_names, position=targets))
    assert "disabled" in engine.command_buffer.snapshot().last_reject_reason
    assert engine.command_buffer.snapshot().last_received_monotonic == snapshot.last_received_monotonic


@pytest.mark.parametrize("invalid_frame", [
    "length", "duplicate_base", "duplicate_control", "nonfinite_base", "nonfinite_control",
    "unknown", "feedback_only", "jump", "unnamed",
])
def test_invalid_fake_joint_frames_do_not_replace_hold(simulator, invalid_frame):
    engine, bridge = simulator
    asyncio.run(engine.load_task("CASBOT_02_7DA", "empty"))
    assert _switch(bridge, True).success
    snapshot = engine.command_buffer.snapshot()
    names = list(engine.command_buffer.control_joint_names) + ["linear"]
    positions = list(snapshot.target_positions) + [0.1]
    if invalid_frame == "length":
        positions.pop()
    elif invalid_frame == "duplicate_base":
        names.append("linear")
        positions.append(0.1)
    elif invalid_frame == "duplicate_control":
        names.append(names[0])
        positions.append(positions[0])
    elif invalid_frame == "nonfinite_base":
        positions[-1] = float("nan")
    elif invalid_frame == "nonfinite_control":
        positions[0] = float("inf")
    elif invalid_frame == "unknown":
        names[-1] = "unknown_joint"
    elif invalid_frame == "feedback_only":
        names[0] = "waist_yaw_joint"
    elif invalid_frame == "jump":
        positions[0] += 1.0
    elif invalid_frame == "unnamed":
        names = []
    bridge._handle_fake_joint_data(SimpleNamespace(name=names, position=positions))
    result = engine.command_buffer.snapshot()
    assert result.target_positions == snapshot.target_positions
    assert result.last_received_monotonic is None


def test_c02_partial_commands_preserve_omitted_targets(simulator, joint_command_handler):
    engine, bridge = simulator
    asyncio.run(engine.load_task("CASBOT_02_7DA", "empty"))
    assert _switch(bridge, True).success
    control_names = engine.command_buffer.control_joint_names
    targets = list(engine.command_buffer.snapshot().target_positions)
    # Establish nonzero head/hand targets before sending arm-only commands.
    targets[14] += 0.05
    targets[16] += 0.1
    joint_command_handler(bridge, SimpleNamespace(name=control_names, position=targets))
    assert engine.command_buffer.snapshot().last_reject_reason == ""

    targets[0] += 0.1
    targets[7] -= 0.1
    joint_command_handler(bridge, SimpleNamespace(
        name=control_names[:14][::-1], position=targets[:14][::-1],
    ))
    assert engine.command_buffer.snapshot().last_reject_reason == ""
    assert engine.command_buffer.snapshot().target_positions == targets

    # A subsequent head-only stop frame must retain the latest arm and hand targets.
    targets[15] += 0.05
    joint_command_handler(bridge, SimpleNamespace(
        name=control_names[14:16], position=targets[14:16],
    ))
    snapshot = engine.command_buffer.snapshot()
    assert snapshot.last_reject_reason == ""
    assert snapshot.target_positions == targets
    assert len(snapshot.target_positions) == 38
    action = engine.action_from_latest_command_sync()
    physics = engine.runtime.physics
    finger_names = load_robot_config(engine.config, "CASBOT_02_7DA").discrete_joint_names
    for name, target in zip(control_names, targets, strict=True):
        actuator_id = physics.model.name2id(f"{name}_position", "actuator")
        if name in finger_names:
            assert action[actuator_id] == pytest.approx(min(target, 0.015))
        else:
            assert action[actuator_id] == pytest.approx(target)
    # Named subsets preserve the final hand target in the command buffer; the
    # downstream physical rate limiter reaches it across subsequent steps.
    for _ in range(10):
        action = engine.action_from_latest_command_sync()
    for name, target in zip(control_names, targets, strict=True):
        actuator_id = physics.model.name2id(f"{name}_position", "actuator")
        assert action[actuator_id] == pytest.approx(target)

    assert _switch(bridge, False).success
    joint_command_handler(bridge, SimpleNamespace(name=[control_names[0]], position=[0.0]))
    assert engine.command_buffer.snapshot().target_positions == targets
    assert engine.command_buffer.snapshot().last_received_monotonic == snapshot.last_received_monotonic


def test_invalid_c02_partial_commands_do_not_replace_hold(simulator, joint_command_handler):
    engine, bridge = simulator
    asyncio.run(engine.load_task("CASBOT_02_7DA", "empty"))
    assert _switch(bridge, True).success
    snapshot = engine.command_buffer.snapshot()
    joint_name = engine.command_buffer.control_joint_names[0]
    held_position = snapshot.target_positions[0]
    for names, positions in [
        ([], []),
        ([joint_name], []),
        ([joint_name, joint_name], [held_position, held_position]),
        ([joint_name, "unknown"], [held_position + 0.1, 0.0]),
        ([joint_name, "waist_yaw_joint"], [held_position + 0.1, 0.0]),
        ([joint_name], [float("nan")]),
        ([joint_name], [float("inf")]),
        ([joint_name], [held_position + 1.0]),
        (["linear", "angular"], [0.0, 0.0]),
    ]:
        joint_command_handler(bridge, SimpleNamespace(name=names, position=positions))
        result = engine.command_buffer.snapshot()
        assert result.target_positions == snapshot.target_positions
        assert result.last_received_monotonic is None


def test_base_pseudo_joint_names_cannot_hide_control_joints(simulator):
    engine, bridge = simulator
    config = replace(bridge.config, fake_base_joint_names=(engine.command_buffer.control_joint_names[0],))
    with pytest.raises(ValueError, match="collide with control joints"):
        RosBridge(config, engine.command_buffer, engine)


def test_ros_entities_expose_both_transports_with_shared_lifecycle(simulator, monkeypatch):
    engine, bridge = simulator
    subscriptions = {}
    services = {}
    publishers = {}
    statuses = []
    joint_state_type = type("JointState", (), {})
    upper_joint_type = type("UpperJointData", (), {})
    switch_type = type("SetBool", (), {})

    class Node:
        def create_subscription(self, message_type, topic, callback, depth):
            subscriptions[topic] = (message_type, callback)

        def create_service(self, service_type, name, callback):
            services[name] = (service_type, callback)

        def create_publisher(self, message_type, topic, depth):
            publishers[topic] = message_type
            return SimpleNamespace(publish=statuses.append)

        def create_timer(self, period, callback):
            pass

        def destroy_node(self):
            pass

    class Executor:
        def add_node(self, node):
            pass

        def spin(self):
            pass

        def shutdown(self):
            pass

    modules = {
        "rclpy": dict(ok=lambda: True, create_node=lambda _: Node(), shutdown=lambda: None),
        "rclpy.executors": dict(SingleThreadedExecutor=Executor),
        "sensor_msgs.msg": dict(JointState=joint_state_type),
        "crb_ros_msg.msg": dict(UpperJointData=upper_joint_type),
        "std_msgs.msg": dict(String=SimpleNamespace),
        "std_srvs.srv": dict(SetBool=switch_type),
    }
    for name, members in modules.items():
        module = ModuleType(name)
        module.__dict__.update(members)
        monkeypatch.setitem(sys.modules, name, module)

    bridge.start()
    try:
        assert subscriptions["/joint_data"] == (joint_state_type, bridge._handle_fake_joint_data)
        assert subscriptions["/control_mux/input/teleop/joint_cmd"] == (
            upper_joint_type, bridge._handle_joint_data
        )
        assert publishers["/joint_states"] is joint_state_type
        assert publishers["/joint_state"] is joint_state_type
        assert publishers["/robot/left/joint_states"] is joint_state_type
        assert publishers["/robot/right/joint_states"] is joint_state_type
        assert services["/switch_teleoperation"][0] is switch_type
        assert services["/switch_teleoperation"][1] == services["/motion/upper_body_debug"][1]
        switch = services["/switch_teleoperation"][1]
        assert not switch(SimpleNamespace(data=True), SimpleNamespace()).success
        asyncio.run(engine.load_task("CASBOT_02_7DA", "empty"))
        assert switch(SimpleNamespace(data=True), SimpleNamespace()).success
        assert statuses[-1].data == "mode: UPPER_BODY_DEBUG"
        target = list(engine.command_buffer.snapshot().target_positions)
        target[0] += 0.1
        subscriptions["/joint_data"][1](SimpleNamespace(
            name=engine.command_buffer.control_joint_names + ["linear", "linear_y", "angular"],
            position=target + [0.0, 0.0, 0.0],
        ))
        assert engine.command_buffer.snapshot().target_positions == target
        assert services["/motion/upper_body_debug"][1](
            SimpleNamespace(data=False), SimpleNamespace()
        ).success
        assert statuses[-1].data == "mode: IDLE"
    finally:
        bridge.stop()


def test_simulation_state_publisher_is_passive_and_includes_full_object_state(simulator, monkeypatch):
    import json
    from simulator_server.runtime.base import SimulationFrame, ObjectPoseState, PoseState, ContactState
    engine, bridge = simulator
    std_msgs = ModuleType('std_msgs'); std_msgs_msg = ModuleType('std_msgs.msg')
    std_msgs_msg.String = SimpleNamespace; std_msgs.msg = std_msgs_msg
    monkeypatch.setitem(sys.modules, 'std_msgs', std_msgs)
    monkeypatch.setitem(sys.modules, 'std_msgs.msg', std_msgs_msg)
    frame = SimulationFrame('trial', 1, .01, 123456, None,
        [ObjectPoseState('cube', PoseState((1, 2, 3), (0, 0, 0, 1)))],
        [ContactState('contact', 'table', 'cube', '', 'cube', (1, 2, 0), (0, 0, 1), 2.5)],
        'running', {'elapsed': .01})
    engine.latest_frame = frame
    messages = []
    bridge._simulation_state_publisher = SimpleNamespace(publish=messages.append)
    bridge._publish_simulation_state(); bridge._publish_simulation_state()
    assert len(messages) == 1
    data = json.loads(messages[0].data)
    assert data['schema_version'] == 'simulation_state_v1'
    assert data['trial_id'] == 'trial' and data['sequence'] == 1
    assert data['object_poses'][0]['pose']['position'] == dict(x=1, y=2, z=3)
    assert data['object_poses'][0]['pose']['rotation']['w'] == 1
    assert data['contacts'][0]['normal_force'] == 2.5
    assert data['contacts'][0]['normal']['z'] == 1
    assert json.loads(data['task_metrics']['payload_json']) == {'elapsed': .01}
    engine.latest_frame = replace(frame, trial_id='next')
    bridge._publish_simulation_state()
    assert len(messages) == 2
    engine.latest_frame = replace(frame, trial_id='')
    bridge._publish_simulation_state()
    assert len(messages) == 2
    assert not engine.command_buffer.snapshot().teleoperation_enabled

    engine.latest_frame = replace(frame, sim_time=float('nan'), sequence=2)
    bridge._publish_simulation_state()
    assert len(messages) == 2, "Invalid observation must not raise into the ROS command executor"


def test_hand_gesture_frame_reaches_simulator_without_releasing_wrist_protection(simulator, joint_command_handler):
    engine, bridge = simulator
    asyncio.run(engine.load_task("CASBOT_02_7DA", "empty"))
    assert _switch(bridge, True).success
    names = engine.command_buffer.control_joint_names
    targets = list(engine.command_buffer.snapshot().target_positions)
    wrist_index = names.index("right_wrist_yaw_joint")
    finger_index = names.index("right_index_proximal_joint")
    targets[wrist_index] += 0.1
    targets[finger_index] = 1.2
    joint_command_handler(bridge, SimpleNamespace(name=names, position=targets))
    assert engine.command_buffer.snapshot().last_reject_reason == ""
    assert engine.command_buffer.snapshot().target_positions == targets
    engine._step_locked()
    rejected = list(targets)
    rejected[wrist_index] += 1.0
    rejected[finger_index] = 0.0
    joint_command_handler(bridge, SimpleNamespace(name=names, position=rejected))
    assert "target jump" in engine.command_buffer.snapshot().last_reject_reason
    assert engine.command_buffer.snapshot().target_positions == targets
