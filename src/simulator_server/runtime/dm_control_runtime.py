from __future__ import annotations

import json
import time
from pathlib import Path
from typing import Any

import numpy as np

from simulator_server.config import AppConfig
from simulator_server.runtime.base import (
    ObjectConfigState,
    ObjectPoseState,
    PoseState,
    RobotConfigState,
    RobotJointState,
    SceneConfigState,
    SimulationFrame,
    SimulationRuntime,
)


class DmControlRuntime(SimulationRuntime):
    """dm_control-backed runtime.

    This class keeps dm_control imports lazy so the server package can be inspected
    and tested on machines where MuJoCo/OpenGL is not installed yet.
    """

    def __init__(self, config: AppConfig):
        self.config = config
        self.physics = None
        self.current_scene: SceneConfigState | None = None
        self.current_trial_id = ""
        self.sequence = 0
        self._started_at = 0.0

    def load_task(self, robot_type: str, task_type: str) -> SceneConfigState:
        task_config = self._task_config(task_type)
        mjcf_path = self._resolve_mjcf_path(task_config)

        if mjcf_path.exists():
            self.physics = self._load_physics(mjcf_path)
            scene = self._build_scene_config_from_physics(robot_type, task_type, task_config)
        else:
            scene = self._build_placeholder_scene_config(robot_type, task_type, task_config)

        self.current_scene = scene
        return scene

    def reset_trial(self, trial_context: dict[str, Any], random_seed: int) -> SceneConfigState:
        if self.current_scene is None:
            self.load_task(
                trial_context.get("robot_type", ""),
                trial_context.get("task_type", ""),
            )
        self.sequence = 0
        if self.physics is not None:
            np.random.seed(random_seed)
            self.physics.reset()
        return self.current_scene

    def start_trial(self, trial_id: str) -> float:
        self.current_trial_id = trial_id
        self.sequence = 0
        self._started_at = time.time()
        return self._sim_time()

    def stop_trial(self, trial_id: str, reason: str) -> float:
        if trial_id == self.current_trial_id:
            self.current_trial_id = ""
        return self._sim_time()

    def step(self, trial_id: str) -> SimulationFrame:
        if self.physics is not None:
            self.physics.step()
        self.sequence += 1
        return SimulationFrame(
            trial_id=trial_id,
            sequence=self.sequence,
            sim_time=self._sim_time(),
            timestamp_utc_ms=int(time.time() * 1000),
            robot=self._robot_state(),
            object_poses=self._object_poses(),
            contacts=[],
            task_state="running",
            task_payload={},
        )

    def _task_config(self, task_type: str) -> dict[str, Any]:
        registry = (self.config.tasks.get("registry") or {})
        if task_type not in registry:
            raise ValueError(f"Unknown task_type: {task_type}")
        return registry[task_type] or {}

    def _resolve_mjcf_path(self, task_config: dict[str, Any]) -> Path:
        mjcf_path = Path(task_config.get("mjcf_path", ""))
        if mjcf_path.is_absolute():
            return mjcf_path
        return (self.config.simulation.asset_root.parent / mjcf_path).resolve()

    @staticmethod
    def _load_physics(mjcf_path: Path):
        from dm_control import mujoco

        return mujoco.Physics.from_xml_path(str(mjcf_path))

    def _build_scene_config_from_physics(
        self,
        robot_type: str,
        task_type: str,
        task_config: dict[str, Any],
    ) -> SceneConfigState:
        joint_names = []
        joint_min = []
        joint_max = []

        if self.physics is not None:
            model = self.physics.model
            for joint_id in range(model.njnt):
                name = model.id2name(joint_id, "joint") or f"joint_{joint_id}"
                joint_names.append(name)
                joint_min.append(float(model.jnt_range[joint_id][0]))
                joint_max.append(float(model.jnt_range[joint_id][1]))

        return SceneConfigState(
            scene_id=task_config.get("scene_id", task_type),
            task_type=task_type,
            robot_type=robot_type,
            robot_config=RobotConfigState(
                robot_type=robot_type,
                joint_names=joint_names,
                joint_min=joint_min,
                joint_max=joint_max,
            ),
            objects=[],
        )

    @staticmethod
    def _build_placeholder_scene_config(
        robot_type: str,
        task_type: str,
        task_config: dict[str, Any],
    ) -> SceneConfigState:
        return SceneConfigState(
            scene_id=task_config.get("scene_id", task_type),
            task_type=task_type,
            robot_type=robot_type,
            robot_config=RobotConfigState(
                robot_type=robot_type,
                joint_names=[],
                joint_min=[],
                joint_max=[],
            ),
            objects=[
                ObjectConfigState(
                    object_id="placeholder_object",
                    semantic_type="task_object",
                    body_name="placeholder_object",
                    initial_pose=PoseState(
                        position=(0.0, 0.0, 0.0),
                        rotation=(0.0, 0.0, 0.0, 1.0),
                    ),
                )
            ],
        )

    def _robot_state(self) -> RobotJointState | None:
        if self.physics is None or self.current_scene is None:
            return None
        joint_names = self.current_scene.robot_config.joint_names
        qpos = self.physics.data.qpos.copy().astype(float).tolist()
        qvel = self.physics.data.qvel.copy().astype(float).tolist()
        return RobotJointState(joint_names=joint_names, qpos=qpos, qvel=qvel)

    def _object_poses(self) -> list[ObjectPoseState]:
        if self.current_scene is None:
            return []
        if self.physics is None:
            return [
                ObjectPoseState(object_id=obj.object_id, pose=obj.initial_pose)
                for obj in self.current_scene.objects
            ]
        return []

    def _sim_time(self) -> float:
        if self.physics is not None:
            return float(self.physics.data.time)
        if self._started_at <= 0:
            return 0.0
        return time.time() - self._started_at


def payload_json(payload: dict[str, Any]) -> str:
    return json.dumps(payload, ensure_ascii=True, sort_keys=True)
