from simulator_server.control.command_buffer import CommandBuffer


def test_command_buffer_orders_named_positions():
    buffer = CommandBuffer(
        ["joint_a", "joint_b"],
        max_target_jump=1.0,
        command_timeout_sec=0.25,
    )
    buffer.set_teleoperation_enabled(True)

    assert buffer.submit(["joint_b", "joint_a"], [0.2, 0.1], now=1.0)

    snapshot = buffer.snapshot(now=1.1)
    assert snapshot.target_positions == [0.1, 0.2]
    assert not snapshot.stale


def test_command_buffer_rejects_missing_names():
    buffer = CommandBuffer(
        ["joint_a"],
        max_target_jump=1.0,
        command_timeout_sec=0.25,
    )
    buffer.set_teleoperation_enabled(True)

    assert not buffer.submit([], [], now=1.0)
    assert "names" in buffer.snapshot(now=1.0).last_reject_reason


def test_command_buffer_rejects_large_target_jump():
    buffer = CommandBuffer(
        ["joint_a"],
        max_target_jump=0.5,
        command_timeout_sec=0.25,
    )
    buffer.set_teleoperation_enabled(True)

    assert buffer.submit(["joint_a"], [0.0], now=1.0)
    assert not buffer.submit(["joint_a"], [1.0], now=1.1)
    assert "target jump" in buffer.snapshot(now=1.1).last_reject_reason


def test_command_buffer_marks_stale_but_holds_target():
    buffer = CommandBuffer(
        ["joint_a"],
        max_target_jump=1.0,
        command_timeout_sec=0.25,
    )
    buffer.set_teleoperation_enabled(True)
    assert buffer.submit(["joint_a"], [0.1], now=1.0)

    snapshot = buffer.snapshot(now=1.3)
    assert snapshot.stale
    assert snapshot.target_positions == [0.1]


def test_reset_discards_previous_trial_and_checks_jumps_from_measured_hold():
    buffer = CommandBuffer(["joint_a"], max_target_jump=0.25, command_timeout_sec=0.25)
    buffer.set_teleoperation_enabled(True)
    assert buffer.submit(["joint_a"], [1.0], now=1.0)

    buffer.reset([0.0])
    snapshot = buffer.snapshot(now=2.0)
    assert snapshot.target_positions == [0.0]
    assert snapshot.last_received_monotonic is None
    assert not snapshot.teleoperation_enabled
    assert not buffer.submit(["joint_a"], [0.1], now=2.0)

    buffer.reset([0.0], teleoperation_enabled=True)
    assert not buffer.submit(["joint_a"], [1.0], now=2.1)
    assert buffer.submit(["joint_a"], [0.1], now=2.2)
