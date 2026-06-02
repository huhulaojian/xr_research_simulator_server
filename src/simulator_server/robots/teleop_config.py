from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
from typing import Any

import yaml

from simulator_server.config import TeleopServerConfig


@dataclass(frozen=True)
class TeleopRobotConfig:
    control_joint_names: list[str]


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

    return TeleopRobotConfig(control_joint_names=joint_names)


def _load_yaml(path: Path) -> dict[str, Any]:
    if not path.exists():
        raise FileNotFoundError(f"Teleop robot config does not exist: {path}")
    with path.open("r", encoding="utf-8") as f:
        data = yaml.safe_load(f) or {}
    if not isinstance(data, dict):
        raise ValueError(f"Teleop robot config must be a YAML mapping: {path}")
    return data
