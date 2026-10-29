from pathlib import Path

import pytest

from simulator_server.config import TeleopServerConfig
from simulator_server.robots.teleop_config import load_teleop_robot_config


def test_load_teleop_robot_config_reads_control_joint_names(tmp_path: Path):
    path = tmp_path / "robot.yaml"
    path.write_text("control_joint_names: [joint_a, joint_b]\n", encoding="utf-8")
    config = TeleopServerConfig(
        root=tmp_path,
        robot_config=path,
        joint_names_source="control_joint_names",
        require_joint_name_alignment=True,
    )

    robot_config = load_teleop_robot_config(config)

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
    config = TeleopServerConfig(tmp_path, path, "control_joint_names", True)
    with pytest.raises(ValueError, match=error):
        load_teleop_robot_config(config)
