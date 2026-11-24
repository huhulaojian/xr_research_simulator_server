from __future__ import annotations

from dataclasses import dataclass, field
import math
from pathlib import Path
from typing import Any

import yaml

from simulator_server.config import AppConfig
from simulator_server.control.finger_motion import FingerMotionConfig


@dataclass(frozen=True)
class RobotConfig:
    control_joint_names: list[str]
    additional_feedback_joint_names: list[str] = field(default_factory=list)
    initial_joint_positions: dict[str, float] = field(default_factory=dict)
    allow_partial_commands: bool = False
    joint_state_topics: dict[str, list[str] | None] = field(default_factory=dict)
    discrete_joint_names: list[str] = field(default_factory=list)
    finger_motion: FingerMotionConfig | None = None


def load_robot_config(config: AppConfig, robot_type: str) -> RobotConfig:
    return read_robot_config(config.robot_assets[robot_type].robot_config)


def read_robot_config(path: Path) -> RobotConfig:
    data = _load_yaml(path)
    value = data.get("control_joint_names")
    if not isinstance(value, list) or not value:
        raise ValueError(f"Missing non-empty 'control_joint_names' in {path}")

    joint_names = []
    seen = set()
    for item in value:
        if not isinstance(item, str) or not item:
            raise ValueError(f"Invalid joint name in {path}: {item!r}")
        if item in seen:
            raise ValueError(f"Duplicate control joint name in {path}: {item}")
        seen.add(item)
        joint_names.append(item)

    discrete_names = data.get("discrete_joint_names", [])
    if (
        not isinstance(discrete_names, list)
        or any(not isinstance(name, str) or name not in joint_names for name in discrete_names)
        or len(set(discrete_names)) != len(discrete_names)
    ):
        raise ValueError("discrete_joint_names must be unique configured control joints")

    feedback_names = data.get("additional_feedback_joint_names", [])
    if not isinstance(feedback_names, list):
        raise ValueError(f"additional_feedback_joint_names must be a list in {path}")
    for name in feedback_names:
        if not isinstance(name, str) or not name:
            raise ValueError(f"Invalid feedback joint name in {path}: {name!r}")
        if name in seen:
            raise ValueError(f"Duplicate feedback joint name in {path}: {name}")
        seen.add(name)

    initial_positions = data.get("initial_joint_positions", {})
    if not isinstance(initial_positions, dict):
        raise ValueError("initial_joint_positions must be a mapping")
    for name, position in initial_positions.items():
        if (
            not isinstance(name, str) or not name
            or not isinstance(position, (int, float)) or not math.isfinite(position)
        ):
            raise ValueError(f"Invalid initial joint position: {name}={position!r}")
    allow_partial = data.get("allow_partial_commands", False)
    if not isinstance(allow_partial, bool):
        raise ValueError("allow_partial_commands must be a boolean")

    topics = data.get("joint_state_topics", {})
    if not isinstance(topics, dict):
        raise ValueError("joint_state_topics must be a mapping")
    feedback_topics = {}
    for topic, names in topics.items():
        if not isinstance(topic, str) or not topic:
            raise ValueError("joint_state_topics must contain non-empty topic names")
        if names == "all":
            feedback_topics[topic] = None
        elif (
            isinstance(names, list) and names
            and all(isinstance(name, str) and name in seen for name in names)
            and len(set(names)) == len(names)
        ):
            feedback_topics[topic] = names
        else:
            raise ValueError(f"Invalid joint_state_topics joints for {topic}: {names!r}")

    return RobotConfig(
        control_joint_names=joint_names,
        additional_feedback_joint_names=feedback_names,
        initial_joint_positions=initial_positions,
        allow_partial_commands=allow_partial,
        joint_state_topics=feedback_topics,
        discrete_joint_names=discrete_names,
        finger_motion=FingerMotionConfig.from_mapping(data["finger_motion"]) if "finger_motion" in data else None,
    )


def _load_yaml(path: Path) -> dict[str, Any]:
    if not path.exists():
        raise FileNotFoundError(f"Robot config does not exist: {path}")
    with path.open("r", encoding="utf-8") as f:
        data = yaml.safe_load(f) or {}
    if not isinstance(data, dict):
        raise ValueError(f"Robot config must be a YAML mapping: {path}")
    return data
