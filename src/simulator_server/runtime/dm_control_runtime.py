from __future__ import annotations

import json
import logging
import time
from pathlib import Path
from typing import Any

import numpy as np

from simulator_server.config import AppConfig
from simulator_server.robots.teleop_config import load_teleop_robot_config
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


class NativeMujocoPhysics:
    def __init__(self, model, data, mujoco_module):
        self.model = model
        self.data = data
        self._mujoco = mujoco_module

    @classmethod
    def from_xml_path(cls, mjcf_path: Path):
        import mujoco

        model = mujoco.MjModel.from_xml_path(str(mjcf_path))
        data = mujoco.MjData(model)
        return cls(model, data, mujoco)

    def step(self) -> None:
        self._mujoco.mj_step(self.model, self.data)

    def reset(self) -> None:
        self._mujoco.mj_resetData(self.model, self.data)

    def name2id(self, name: str, kind: str) -> int:
        obj_type = {
            "actuator": self._mujoco.mjtObj.mjOBJ_ACTUATOR,
            "joint": self._mujoco.mjtObj.mjOBJ_JOINT,
        }[kind]
        object_id = self._mujoco.mj_name2id(self.model, obj_type, name)
        if object_id < 0:
            raise ValueError(f"Unknown MuJoCo {kind}: {name}")
        return int(object_id)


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
        self._control_joint_names = load_teleop_robot_config(
            config.teleop_server
        ).control_joint_names
        self._actuator_ids_by_joint: dict[str, int] = {}

    def load_task(self, robot_type: str, task_type: str) -> SceneConfigState:
        task_config = self._task_config(task_type)
        mjcf_path = self._resolve_mjcf_path(task_config)

        if mjcf_path.exists():
            self.physics = self._load_physics(mjcf_path)
            self._build_actuator_map()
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

    def set_joint_position_targets(self, joint_names: list[str], positions: list[float]) -> None:
        if self.physics is None:
            return
        if len(joint_names) != len(positions):
            raise ValueError("joint_names and positions must have the same length")
        for joint_name, position in zip(joint_names, positions, strict=True):
            actuator_id = self._actuator_ids_by_joint.get(joint_name)
            if actuator_id is None:
                raise ValueError(f"No position actuator for joint: {joint_name}")
            self.physics.data.ctrl[actuator_id] = float(position)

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

        try:
            return mujoco.Physics.from_xml_path(str(mjcf_path))
        except AttributeError as exc:
            if "flex_bandwidth" not in str(exc):
                raise
            logging.warning(
                "dm_control is incompatible with the installed mujoco package; "
                "falling back to native mujoco runtime for %s",
                mjcf_path,
            )
            return NativeMujocoPhysics.from_xml_path(mjcf_path)

    def _build_actuator_map(self) -> None:
        if self.physics is None:
            self._actuator_ids_by_joint = {}
            return
        model = self.physics.model
        actuator_ids_by_joint = {}
        for joint_name in self._control_joint_names:
            actuator_name = f"{joint_name}_position"
            actuator_id = self._name2id(actuator_name, "actuator")
            actuator_ids_by_joint[joint_name] = int(actuator_id)
        self._actuator_ids_by_joint = actuator_ids_by_joint

    def _build_scene_config_from_physics(
        self,
        robot_type: str,
        task_type: str,
        task_config: dict[str, Any],
    ) -> SceneConfigState:
        joint_names = list(self._control_joint_names)
        joint_min = []
        joint_max = []

        if self.physics is not None:
            model = self.physics.model
            for name in joint_names:
                joint_id = self._name2id(name, "joint")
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

    def _build_placeholder_scene_config(
        self,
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
                joint_names=list(self._control_joint_names),
                joint_min=[0.0] * len(self._control_joint_names),
                joint_max=[0.0] * len(self._control_joint_names),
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
        qpos = []
        qvel = []
        model = self.physics.model
        data = self.physics.data
        for name in joint_names:
            joint_id = self._name2id(name, "joint")
            qpos_addr = int(model.jnt_qposadr[joint_id])
            dof_addr = int(model.jnt_dofadr[joint_id])
            qpos.append(float(data.qpos[qpos_addr]))
            qvel.append(float(data.qvel[dof_addr]))
        return RobotJointState(joint_names=joint_names, qpos=qpos, qvel=qvel)

    def _name2id(self, name: str, kind: str) -> int:
        if hasattr(self.physics, "name2id"):
            return self.physics.name2id(name, kind)
        return self.physics.model.name2id(name, kind)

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
