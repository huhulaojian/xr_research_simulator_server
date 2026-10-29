from __future__ import annotations

from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

import yaml

from simulator_server.config import TeleopServerConfig


@dataclass(frozen=True)
class TeleopRobotConfig:
    control_joint_names: list[str]
    additional_feedback_joint_names: list[str] = field(default_factory=list)


def load_teleop_robot_config(config: TeleopServerConfig) -> TeleopRobotConfig:
    data = _load_yaml(config.robot_config)
    value = data.get(config.joint_names_source)
    if not isinstance(value, list) or not value:
        raise ValueError(
            f"Missing non-empty {config.joint_names_source!r} in {config.robot_config}"
        )

    joint_names = []
    seen = set()
    for item in value:
        if not isinstance(item, str) or not item:
            raise ValueError(f"Invalid joint name in {config.robot_config}: {item!r}")
        if item in seen:
            raise ValueError(f"Duplicate control joint name in {config.robot_config}: {item}")
        seen.add(item)
        joint_names.append(item)

    feedback_names = data.get("additional_feedback_joint_names", [])
    if not isinstance(feedback_names, list):
        raise ValueError(f"additional_feedback_joint_names must be a list in {config.robot_config}")
    for name in feedback_names:
        if not isinstance(name, str) or not name:
            raise ValueError(f"Invalid feedback joint name in {config.robot_config}: {name!r}")
        if name in seen:
            raise ValueError(f"Duplicate feedback joint name in {config.robot_config}: {name}")
        seen.add(name)

    return TeleopRobotConfig(
        control_joint_names=joint_names,
        additional_feedback_joint_names=feedback_names,
    )


def _load_yaml(path: Path) -> dict[str, Any]:
    if not path.exists():
        raise FileNotFoundError(f"Teleop robot config does not exist: {path}")
    with path.open("r", encoding="utf-8") as f:
        data = yaml.safe_load(f) or {}
    if not isinstance(data, dict):
        raise ValueError(f"Teleop robot config must be a YAML mapping: {path}")
    return data
