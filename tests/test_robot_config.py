from pathlib import Path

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
