from __future__ import annotations

from dataclasses import dataclass, field
from typing import Any

from simulator_server.control.command import CommandBufferSnapshot


@dataclass(frozen=True)
class PoseState:
    position: tuple[float, float, float]
    rotation: tuple[float, float, float, float]


@dataclass(frozen=True)
class RobotConfigState:
    robot_type: str
    joint_names: list[str]
    joint_min: list[float]
    joint_max: list[float]


@dataclass(frozen=True)
class ObjectConfigState:
    object_id: str
    semantic_type: str
    body_name: str
    initial_pose: PoseState


@dataclass(frozen=True)
class SceneConfigState:
    scene_id: str
    task_type: str
    robot_type: str
    robot_config: RobotConfigState
    objects: list[ObjectConfigState] = field(default_factory=list)


@dataclass(frozen=True)
class RobotJointState:
    joint_names: list[str]
    qpos: list[float]
    qvel: list[float]


@dataclass(frozen=True)
class ObjectPoseState:
    object_id: str
    pose: PoseState


@dataclass(frozen=True)
class ContactState:
    contact_id: str
    body_a: str
    body_b: str
    object_id_a: str
    object_id_b: str
    position: tuple[float, float, float]
    normal: tuple[float, float, float]
    normal_force: float


@dataclass(frozen=True)
class SimulationFrame:
    trial_id: str
    sequence: int
    sim_time: float
    timestamp_utc_ms: int
    robot: RobotJointState | None
    object_poses: list[ObjectPoseState]
    contacts: list[ContactState]
    task_state: str
    task_payload: dict[str, Any]


class SimulationRuntime:
    def hold_current_position(self) -> RobotJointState | None:
        """Set controlled actuators to the current measured pose without stepping."""
        raise NotImplementedError

    def load_task(self, robot_type: str, task_type: str, task: Any) -> SceneConfigState:
        raise NotImplementedError

    def reset_trial(self, trial_context: dict[str, Any], random_seed: int) -> SceneConfigState:
        raise NotImplementedError

    def start_trial(self, trial_id: str) -> float:
        raise NotImplementedError

    def stop_trial(self, trial_id: str, reason: str) -> float:
        raise NotImplementedError

    def step(self, trial_id: str, command: CommandBufferSnapshot) -> SimulationFrame:
        raise NotImplementedError
