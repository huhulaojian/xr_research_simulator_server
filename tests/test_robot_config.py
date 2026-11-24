from pathlib import Path

import pytest

from simulator_server.robots.robot_config import read_robot_config


def test_read_robot_config_reads_control_joint_names(tmp_path: Path):
    path = tmp_path / "robot.yaml"
    path.write_text("control_joint_names: [joint_a, joint_b]\n", encoding="utf-8")
    robot_config = read_robot_config(path)

    assert robot_config.control_joint_names == ["joint_a", "joint_b"]
    assert robot_config.additional_feedback_joint_names == []


@pytest.mark.parametrize(
    "feedback, error",
    [
        ("waist_yaw_joint", "must be a list"),
        ("[null]", "Invalid feedback joint"),
        ("[joint_a]", "Duplicate feedback joint"),
        ("[waist_yaw_joint, waist_yaw_joint]", "Duplicate feedback joint"),
    ],
)
def test_reject_invalid_additional_feedback_joints(tmp_path, feedback, error):
    path = tmp_path / "robot.yaml"
    path.write_text(
        f"control_joint_names: [joint_a]\nadditional_feedback_joint_names: {feedback}\n"
    )
    with pytest.raises(ValueError, match=error):
        read_robot_config(path)


@pytest.mark.parametrize("extra, error", [
    ({"allow_partial_commands": "true"}, "must be a boolean"),
    ({"initial_joint_positions": []}, "must be a mapping"),
    ({"initial_joint_positions": {"joint_a": float("nan")}}, "Invalid initial"),
    ({"joint_state_topics": []}, "must be a mapping"),
    ({"joint_state_topics": {"/state": ["unknown"]}}, "Invalid joint_state_topics"),
    ({"joint_state_topics": {"/state": ["joint_a", "joint_a"]}}, "Invalid joint_state_topics"),
])
def test_invalid_robot_initial_pose_and_feedback_config(tmp_path, extra, error):
    import yaml

    path = tmp_path / "robot.yaml"
    path.write_text(yaml.safe_dump({"control_joint_names": ["joint_a"], **extra}))
    with pytest.raises(ValueError, match=error):
        read_robot_config(path)


@pytest.mark.parametrize("discrete", ["joint_a", "[unknown]", "[joint_a, joint_a]", "[null]"])
def test_discrete_joints_must_be_unique_control_joints(tmp_path, discrete):
    path = tmp_path / "robot.yaml"
    path.write_text(f"control_joint_names: [joint_a]\ndiscrete_joint_names: {discrete}\n")
    with pytest.raises(ValueError, match="discrete_joint_names"):
        read_robot_config(path)


def test_brainco_discrete_policy_lists_fingers_but_keeps_all_wrists_protected():
    robot_config = read_robot_config(Path("configs/robot_c02_brainco_arms.yaml"))
    assert len(robot_config.discrete_joint_names) == 22
    assert set(robot_config.discrete_joint_names) < set(robot_config.control_joint_names)
    assert not any("wrist" in name for name in robot_config.discrete_joint_names)
