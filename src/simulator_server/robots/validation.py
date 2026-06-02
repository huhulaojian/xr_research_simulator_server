from __future__ import annotations

import xml.etree.ElementTree as ET
from pathlib import Path


def validate_robot_asset(
    robot_xml: Path,
    control_joint_names: list[str],
    *,
    require_actuators: bool,
) -> None:
    if not robot_xml.exists():
        raise FileNotFoundError(f"Robot XML does not exist: {robot_xml}")

    root = ET.parse(robot_xml).getroot()
    joint_names = {
        element.attrib["name"]
        for element in root.iter("joint")
        if "name" in element.attrib and element.attrib.get("type") != "free"
    }
    missing_joints = [name for name in control_joint_names if name not in joint_names]
    if missing_joints:
        raise ValueError(f"Robot XML missing control joints: {missing_joints}")

    if require_actuators:
        actuator_joints = {
            element.attrib["joint"]
            for element in root.iter()
            if element.tag in {"position", "motor", "velocity", "general"}
            and "joint" in element.attrib
        }
        missing_actuators = [
            name for name in control_joint_names if name not in actuator_joints
        ]
        if missing_actuators:
            raise ValueError(
                f"Robot XML missing actuators for control joints: {missing_actuators}"
            )
