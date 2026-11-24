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


def test_partial_commands_require_existing_hold_and_explicit_enablement():
    command_buffer = CommandBuffer(
        ["joint_a", "joint_b"], max_target_jump=0.25, command_timeout_sec=0.25,
    )
    command_buffer.reset(teleoperation_enabled=True, allow_partial_commands=True)
    assert not command_buffer.submit(["joint_a"], [0.1], now=1.0)
    assert command_buffer.snapshot().target_positions is None

    command_buffer.reset([0.0, 0.2], teleoperation_enabled=True, allow_partial_commands=True)
    assert command_buffer.submit(["joint_a"], [0.1], now=2.0)
    snapshot = command_buffer.snapshot(now=2.3)
    assert snapshot.target_positions == [0.1, 0.2]
    assert snapshot.stale

    # Resetting with the default strict policy must discard the previous partial policy.
    command_buffer.reset([0.0, 0.0], teleoperation_enabled=True)
    assert not command_buffer.submit(["joint_a"], [0.1], now=3.0)
    assert command_buffer.snapshot().target_positions == [0.0, 0.0]


def test_discrete_finger_pose_switch_keeps_wrist_motion_in_same_frame():
    command_buffer = CommandBuffer(
        ["wrist", "finger"], max_target_jump=0.25, command_timeout_sec=0.25,
    )
    command_buffer.reset([0.0, 0.0], teleoperation_enabled=True, discrete_joint_names=["finger"])
    assert command_buffer.submit(["wrist", "finger"], [0.1, 1.2], now=1.0)
    assert command_buffer.submit(["wrist", "finger"], [0.2, 0.0], now=1.1)
    assert command_buffer.snapshot(now=1.1).target_positions == [0.2, 0.0]
    # A genuine wrist jump still rejects the entire command atomically.
    assert not command_buffer.submit(["wrist", "finger"], [1.0, 1.2], now=1.2)
    assert command_buffer.snapshot(now=1.2).target_positions == [0.2, 0.0]
    assert "target jump" in command_buffer.snapshot(now=1.2).last_reject_reason


def test_discrete_joints_still_require_finite_named_values_and_reset_policy():
    command_buffer = CommandBuffer(["finger"], max_target_jump=0.25, command_timeout_sec=0.25)
    command_buffer.reset([0.0], teleoperation_enabled=True, discrete_joint_names=["finger"])
    assert not command_buffer.submit(["finger"], [float("nan")], now=1.0)
    assert not command_buffer.submit(["unknown"], [1.2], now=1.0)
    assert command_buffer.submit(["finger"], [1.2], now=1.1)
    command_buffer.reset([0.0], teleoperation_enabled=True)
    assert not command_buffer.submit(["finger"], [1.2], now=2.0)
