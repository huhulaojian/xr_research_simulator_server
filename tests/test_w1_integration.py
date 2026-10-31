import asyncio
import sys
from types import ModuleType, SimpleNamespace

import numpy as np
import pytest

from simulator_server.main import _build_components
from simulator_server.proto_convert import robot_state_to_pb
from simulator_server.robots.robot_config import load_robot_config
from simulator_server.ros.bridge import RosBridge
from simulator_server.viewer import load_viewer_task


@pytest.fixture
def simulator():
    components = _build_components(SimpleNamespace(config="configs/simulator_server.yaml"))
    return components.engine, RosBridge(
        components.config.ros, components.command_buffer, components.engine
    )


def _load(engine, task_type="empty", robot_type="CASBOT_W1"):
    return asyncio.run(engine.load_task(robot_type, task_type))


@pytest.mark.parametrize("task_type", ["empty", "pick_place", "push_t", "insert_block"])
def test_w1_tracks_all_control_groups_and_resets_linkages(simulator, task_type):
    engine, bridge = simulator
    scene = _load(engine, task_type)
    expected_names = (
        [f"left_joint{index}" for index in range(1, 8)]
        + [f"right_joint{index}" for index in range(1, 8)]
        + ["head_yaw_joint", "head_pitch_joint", "waist_pitch_joint", "waist_updown_joint"]
        + ["left_gripper", "right_gripper"]
    )
    assert scene.robot_config.joint_names == expected_names
    assert engine.command_buffer.control_joint_names == expected_names
    physics = engine.runtime.physics
    initial = list(engine.command_buffer.snapshot().target_positions)
    assert initial[-2:] == [1.0, 1.0]
    equality_residuals = physics.data.efc_pos[physics.data.efc_type == 0]
    np.testing.assert_allclose(equality_residuals, 0.0, atol=1e-8)
    assert physics.named.data.qpos["waist_updown_joint2"] == pytest.approx(initial[17])
    for _ in range(400):
        engine._step_locked()
    np.testing.assert_allclose(engine.latest_frame.robot.qpos, initial, atol=0.03)

    engine.set_teleoperation_enabled(True)
    targets = list(engine.command_buffer.snapshot().target_positions)
    for index, delta in {0: 0.1, 7: -0.1, 14: 0.1, 15: 0.1, 16: 0.1,
                         17: 0.05, 18: -0.2, 19: -0.15}.items():
        targets[index] += delta
    base_names = list(bridge.config.fake_base_joint_names)
    bridge._handle_fake_joint_data(SimpleNamespace(
        name=expected_names[::-1] + base_names,
        position=targets[::-1] + [0.0] * len(base_names),
    ))
    assert engine.command_buffer.snapshot().last_reject_reason == ""
    for _ in range(400):
        engine._step_locked()
    state = engine.latest_frame.robot
    np.testing.assert_allclose(state.qpos, targets, atol=0.03)
    assert np.isfinite(state.qvel).all()
    assert list(robot_state_to_pb(state).joint_names) == expected_names
    assert physics.named.data.qpos["left_Driver_2_joint"] == pytest.approx(
        state.qpos[18], abs=0.01
    )
    assert physics.named.data.qpos["waist_updown_joint2"] == pytest.approx(
        state.qpos[17], abs=0.01
    )

    engine.set_teleoperation_enabled(False)
    asyncio.run(engine.reset_trial({"task_type": task_type}, 42))
    assert engine.command_buffer.snapshot().target_positions == initial
    assert not engine.command_buffer.snapshot().teleoperation_enabled
    engine._step_locked()
    assert engine.latest_frame.robot.joint_names == expected_names


def test_robot_switch_reuses_buffer_and_discards_previous_commands(simulator):
    engine, bridge = simulator
    original_buffer = engine.command_buffer
    for robot_type, expected_count in [("CASBOT_W1", 20), ("CASBOT_02_7DA", 38),
                                       ("CASBOT_W1", 20)]:
        _load(engine, robot_type=robot_type)
        assert engine.command_buffer is original_buffer
        assert bridge.command_buffer is original_buffer
        assert len(original_buffer.control_joint_names) == expected_count
        assert original_buffer.snapshot().last_received_monotonic is None
        assert not original_buffer.snapshot().teleoperation_enabled
        engine.set_teleoperation_enabled(True)
        target = original_buffer.snapshot().target_positions
        assert original_buffer.submit(original_buffer.control_joint_names, target)
        with pytest.raises(RuntimeError, match="Stop teleoperation"):
            _load(engine, robot_type="CASBOT_W1")
        engine.set_teleoperation_enabled(False)


def test_w1_named_subsets_hold_other_joints_and_reject_invalid_frames(simulator):
    engine, bridge = simulator
    _load(engine)
    engine.set_teleoperation_enabled(True)
    initial = engine.command_buffer.snapshot().target_positions
    bridge._handle_fake_joint_data(SimpleNamespace(name=["left_joint1"], position=[0.1]))
    expected = list(initial)
    expected[0] = 0.1
    assert engine.command_buffer.snapshot().target_positions == expected
    for names, positions in [([], []), (["unknown"], [0.0]), (["left_joint1"], [1.0]),
                             (["left_joint1", "left_joint1"], [0.1, 0.1]),
                             (["left_joint1"], [float("nan")])]:
        bridge._handle_fake_joint_data(SimpleNamespace(name=names, position=positions))
        assert engine.command_buffer.snapshot().target_positions == expected

    engine.set_teleoperation_enabled(False)
    _load(engine, robot_type="CASBOT_02_7DA")
    engine.set_teleoperation_enabled(True)
    initial = engine.command_buffer.snapshot().target_positions
    assert engine.command_buffer.submit(
        [engine.command_buffer.control_joint_names[0]], [initial[0] + 0.1]
    )
    assert engine.command_buffer.snapshot().target_positions == [initial[0] + 0.1, *initial[1:]]


def test_viewer_load_selects_w1_joint_contract(simulator):
    engine, _ = simulator
    load_viewer_task(engine, "empty", "CASBOT_W1")
    assert len(engine.command_buffer.control_joint_names) == 20
    engine.reset_environment_sync()
    engine.set_teleoperation_enabled(True)
    assert engine.command_buffer.snapshot().target_positions[-2:] == [1.0, 1.0]


@pytest.mark.parametrize("profile", ["articulated_fake_joints", "articulated_w1_joint_states"])
def test_both_w1_feedback_profiles_publish_their_measured_joints(simulator, profile, monkeypatch):
    engine, bridge = simulator
    _load(engine)
    engine._step_locked()
    state = engine.latest_frame.robot
    messages = {}

    def publisher(topic):
        messages[topic] = []
        return SimpleNamespace(publish=messages[topic].append)

    bridge._node = SimpleNamespace(
        get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(to_msg=lambda: "same_stamp"))
    )
    bridge._joint_state_publisher = publisher("/joint_states")
    robot_config = load_robot_config(engine.config, "CASBOT_W1")
    bridge._robot_feedback_publishers["CASBOT_W1"] = [
        (publisher(topic), names) for topic, names in robot_config.joint_state_topics.items()
    ]
    sensor_messages = ModuleType("sensor_msgs.msg")
    sensor_messages.JointState = lambda: SimpleNamespace(header=SimpleNamespace())
    monkeypatch.setitem(sys.modules, "sensor_msgs.msg", sensor_messages)
    bridge._node.get_clock = lambda: SimpleNamespace(
        now=lambda: SimpleNamespace(to_msg=lambda: SimpleNamespace(sec=12, nanosec=34))
    )
    bridge._publish_joint_states()
    topics = (["/joint_state"] if profile == "articulated_fake_joints"
              else ["/robot/left/joint_states", "/robot/right/joint_states"])
    observed = {}
    measured = dict(zip(state.joint_names, zip(state.qpos, state.qvel)))
    for topic in topics:
        message = messages[topic][-1]
        assert message.header.stamp.sec == 12
        assert message.header.stamp.nanosec == 34
        assert len(message.name) == len(message.position) == len(message.velocity)
        for name, position, velocity in zip(message.name, message.position, message.velocity):
            assert (position, velocity) == measured[name]
            observed[name] = (position, velocity)
    if profile == "articulated_fake_joints":
        assert observed == measured
    else:
        for side, topic in zip(("left", "right"), topics):
            assert messages[topic][-1].name == [f"{side}_joint{index}" for index in range(1, 8)]
        expected_arms = {name: measured[name] for name in state.joint_names[:14]}
        assert observed == expected_arms
    assert messages["/joint_state"][-1].name == state.joint_names
    assert messages["/joint_states"][-1].name == state.joint_names
    # Switching scenes must stop W1 split feedback without stale frames.
    _load(engine, robot_type="CASBOT_02_7DA")
    bridge._publish_joint_states()
    assert all(len(messages[topic]) == 1 for topic in topics)
    engine._step_locked()
    bridge._publish_joint_states()
    assert all(len(messages[topic]) == 1 for topic in topics)
