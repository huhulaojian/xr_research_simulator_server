from __future__ import annotations

import argparse
from pathlib import Path

import yaml


def main() -> None:
    parser = argparse.ArgumentParser(
        description="Add simulator-owned MuJoCo position actuators for local robot control joints."
    )
    parser.add_argument("--robot-xml", required=True, type=Path)
    parser.add_argument("--robot-config", required=True, type=Path)
    parser.add_argument("--joint-key", default="control_joint_names")
    parser.add_argument("--kp", default=80.0, type=float)
    args = parser.parse_args()

    joint_names = load_joint_names(args.robot_config, args.joint_key)
    patch_robot_xml(args.robot_xml, joint_names, args.kp)


def load_joint_names(path: Path, key: str) -> list[str]:
    with path.open("r", encoding="utf-8") as f:
        data = yaml.safe_load(f) or {}
    value = data.get(key)
    if not isinstance(value, list) or not value:
        raise ValueError(f"Missing non-empty {key!r} in {path}")
    joint_names = []
    seen = set()
    for item in value:
        if not isinstance(item, str) or not item:
            raise ValueError(f"Invalid joint name in {path}: {item!r}")
        if item in seen:
            raise ValueError(f"Duplicate joint name in {path}: {item}")
        seen.add(item)
        joint_names.append(item)
    return joint_names


def patch_robot_xml(robot_xml: Path, joint_names: list[str], kp: float) -> None:
    text = robot_xml.read_text(encoding="utf-8")
    if "<actuator>" in text:
        raise ValueError(f"{robot_xml} already contains an <actuator> block")
    closing_tag = "</mujoco>"
    if closing_tag not in text:
        raise ValueError(f"{robot_xml} does not contain {closing_tag}")

    actuators = ["  <actuator>"]
    for joint_name in joint_names:
        actuator_name = f"{joint_name}_position"
        actuators.append(
            f'    <position name="{actuator_name}" joint="{joint_name}" kp="{kp:g}"/>'
        )
    actuators.append("  </actuator>")
    actuator_block = "\n".join(actuators)

    text = text.replace(closing_tag, f"{actuator_block}\n{closing_tag}", 1)
    robot_xml.write_text(text, encoding="utf-8")


if __name__ == "__main__":
    main()
