import asyncio
import sys
from types import ModuleType, SimpleNamespace

import numpy as np
import pytest

from simulator_server.config import load_config
from simulator_server.control.command_buffer import CommandBuffer
from simulator_server.core.engine import SimulationEngine
from simulator_server.robots.teleop_config import load_teleop_robot_config
from simulator_server.ros.bridge import RosBridge
from simulator_server.runtime.dm_control_runtime import DmControlRuntime


@pytest.fixture
def simulator():
    config = load_config("configs/simulator_server.yaml")
    joints = load_teleop_robot_config(config.teleop_server).control_joint_names
    buffer = CommandBuffer(joints, max_target_jump=0.25, command_timeout_sec=0.25)
    runtime = DmControlRuntime(config)
    engine = SimulationEngine(config, runtime, buffer)
    return engine, RosBridge(config.ros, buffer, engine)


def _switch(bridge, enabled):
    return bridge._handle_switch_teleoperation(
        SimpleNamespace(data=enabled), SimpleNamespace(success=None, message="")
    )


def test_mode_entry_requires_loaded_physics_and_repeated_calls_preserve_targets(simulator):
    engine, bridge = simulator
    assert not _switch(bridge, True).success
    assert not engine.command_buffer.snapshot().teleoperation_enabled

    asyncio.run(engine.load_task("CASBOT_02_7DA", "empty"))
    assert _switch(bridge, True).success
    snapshot = engine.command_buffer.snapshot()
    target = list(snapshot.target_positions)
    target[0] += 0.1
    bridge._handle_joint_data(SimpleNamespace(
        name=engine.command_buffer.control_joint_names, position=target
    ))
    assert engine.command_buffer.snapshot().target_positions == target
    assert _switch(bridge, True).success
    assert engine.command_buffer.snapshot().target_positions == target

    assert _switch(bridge, False).success
    bridge._handle_joint_data(SimpleNamespace(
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
