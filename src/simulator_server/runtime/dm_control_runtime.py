from __future__ import annotations

import json
import time
import xml.etree.ElementTree as ET
from pathlib import Path
from typing import Any

import numpy as np
from loguru import logger

from simulator_server.config import AppConfig
from simulator_server.control.command import CommandBufferSnapshot
from simulator_server.control.finger_motion import FingerTargetLimiter
from simulator_server.robots.robot_config import load_robot_config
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
from simulator_server.tasks.base import TaskAdapter


_GROUND_GEOM_ATTRIBUTES = {
    "name": "ground",
    "type": "plane",
    "size": "3 3 .01",
    "material": "grid",
}


class DmControlRuntime(SimulationRuntime):
    """dm_control-backed runtime.

    This class keeps dm_control imports lazy so the server package can be inspected
    and tested on machines where MuJoCo/OpenGL is not installed yet.
    """

    def __init__(self, config: AppConfig):
        self.config = config
        self.physics = None
        self.environment = None
        self.task: TaskAdapter | None = None
        self.current_scene: SceneConfigState | None = None
        self.current_trial_id = ""
        self.sequence = 0
        self._started_at = 0.0
        robot_config = load_robot_config(config, config.default_robot_type)
        self._control_joint_names = robot_config.control_joint_names
        self._additional_feedback_joint_names = robot_config.additional_feedback_joint_names
        self._initial_joint_positions = robot_config.initial_joint_positions
        self._actuator_ids_by_joint: dict[str, int] = {}
        self._current_robot_type = ""
        self._finger_motion = None

    def load_task(self, robot_type: str, task_type: str, task: TaskAdapter) -> SceneConfigState:
        self._finger_motion = None
        self._robot_asset(robot_type)
        robot_config = load_robot_config(self.config, robot_type)
        self._current_robot_type = robot_type
        self._control_joint_names = robot_config.control_joint_names
        self._additional_feedback_joint_names = robot_config.additional_feedback_joint_names
        self._initial_joint_positions = robot_config.initial_joint_positions
        task_config = task.task_config
        mjcf_path = self._resolve_mjcf_path(task_config)
        self.task = task

        if mjcf_path.exists():
            self.physics = self._load_physics(mjcf_path)
            self.physics.model.opt.timestep = self.config.simulation.timestep
            self._build_actuator_map()
            self.environment = self._build_environment(self.physics, task)
            self.environment.reset()
            self._apply_robot_initial_positions()
            scene = self._build_scene_config_from_physics(robot_type, task_type, task_config)
            self.current_scene = scene
            self._apply_object_initial_poses()
            self._configure_finger_motion(robot_config)
            logger.info(
                "Loaded task {} with robot {} from MJCF: {}",
                task_type,
                robot_type,
                mjcf_path,
            )
        else:
            self.physics = None
            self.environment = None
            scene = self._build_placeholder_scene_config(robot_type, task_type, task_config)
            logger.info(
                "Loaded task {} with robot {} with placeholder scene; MJCF not found: {}",
                task_type,
                robot_type,
                mjcf_path,
            )

        self.current_scene = scene
        return scene

    def _configure_finger_motion(self, robot_config):
        self._finger_motion = None
        if robot_config.finger_motion is None:
            return
        groups = [[self._actuator_ids_by_joint[name] for name in robot_config.discrete_joint_names
                   if name.startswith(side + "_")] for side in ("left", "right")]
        if not all(groups):
            raise ValueError("BrainCo finger motion requires explicit left/right finger groups")
        self._finger_motion = FingerTargetLimiter(robot_config.finger_motion, groups, self.physics.data.ctrl)

    def _reset_finger_motion(self):
        if self._finger_motion is not None:
            targets = np.array(self.physics.data.ctrl, copy=True)
            for name, actuator in self._actuator_ids_by_joint.items():
                joint = self._name2id(name, "joint")
                targets[actuator] = self.physics.data.qpos[self.physics.model.jnt_qposadr[joint]]
            self._finger_motion.reset(targets)

    def reset_trial(self, trial_context: dict[str, Any], random_seed: int) -> SceneConfigState:
        if self.current_scene is None:
            if self.task is None:
                raise RuntimeError("Cannot reset trial before a task has been loaded")
            self.load_task(
                trial_context.get("robot_type", ""),
                trial_context.get("task_type", ""),
                self.task,
            )
        self.sequence = 0
        np.random.seed(random_seed)
        if self.environment is not None:
            self.environment.reset()
            self._apply_robot_initial_positions()
            self._apply_object_initial_poses()
        elif self.physics is not None:
            self.physics.reset()
            self._apply_robot_initial_positions()
            self._apply_object_initial_poses()
        self._reset_finger_motion()
        return self.current_scene

    def start_trial(self, trial_id: str) -> float:
        self.current_trial_id = trial_id
        self.sequence = 0
        self._started_at = time.time()
        if self._finger_motion is not None:
            self._finger_motion.peak_torque = 0.0
        return self._sim_time()

    def stop_trial(self, trial_id: str, reason: str) -> float:
        if trial_id == self.current_trial_id:
            self.current_trial_id = ""
        return self._sim_time()

    def step(self, trial_id: str, command: CommandBufferSnapshot) -> SimulationFrame:
        return self.step_action(trial_id, self.action_from_command(command))[1]

    def step_action(self, trial_id: str, action) -> tuple[Any, SimulationFrame]:
        time_step = None
        if self.environment is not None:
            time_step = self.environment.step(action)
        elif self.physics is not None:
            self.physics.step()
        self.sequence += 1
        return (
            time_step,
            SimulationFrame(
                trial_id=trial_id,
                sequence=self.sequence,
                sim_time=self._sim_time(),
                timestamp_utc_ms=int(time.time() * 1000),
                robot=self._robot_state(),
                object_poses=self._object_poses(),
                contacts=[],
                task_state="running",
                task_payload={"finger_control": self._finger_motion.diagnostics(self.physics.model, self.physics.data)} if self._finger_motion is not None else {},
            ),
        )

    def action_from_command(self, command: CommandBufferSnapshot) -> np.ndarray:
        return self._build_action(command)

    def hold_current_position(self) -> RobotJointState | None:
        state = self._read_joint_state(self._control_joint_names)
        if state is not None:
            for name, position in zip(state.joint_names, state.qpos, strict=True):
                self.physics.data.ctrl[self._actuator_ids_by_joint[name]] = position
            self._reset_finger_motion()
        return state

    def action_spec(self):
        if self.environment is None:
            raise RuntimeError("Cannot get action spec before loading a dm_control environment")
        return self.environment.action_spec()

    def reset_environment(self):
        if self.environment is None:
            raise RuntimeError("Cannot reset before loading a dm_control environment")
        time_step = self.environment.reset()
        self._apply_robot_initial_positions()
        self._apply_object_initial_poses()
        self._reset_finger_motion()
        return time_step

    def _apply_robot_initial_positions(self) -> None:
        for name, position in self._initial_joint_positions.items():
            self.physics.named.data.qpos[name] = position
        if self._initial_joint_positions:
            self.physics.forward()

    def _resolve_mjcf_path(self, task_config: dict[str, Any]) -> Path:
        if task_config.get("scene_body_path"):
            return self._compose_scene_mjcf(task_config)
        if not task_config.get("mjcf_path"):
            robot_asset = self._robot_asset(self._current_robot_type)
            return self._prepare_mjcf_with_ground(
                robot_asset.source,
                task_config.get("task_type", "robot"),
                robot_asset.base_offset,
            )
        mjcf_path = Path(task_config.get("mjcf_path", ""))
        if mjcf_path.is_absolute():
            return self._prepare_mjcf_with_ground(
                mjcf_path,
                task_config.get("task_type", "task"),
                (0.0, 0.0, 0.0),
            )
        config_path = task_config.get("config_path")
        if config_path:
            candidate = (Path(config_path).parent / mjcf_path).resolve()
            if candidate.exists():
                return self._prepare_mjcf_with_ground(
                    candidate,
                    task_config.get("task_type", "task"),
                    (0.0, 0.0, 0.0),
                )
        return self._prepare_mjcf_with_ground(
            (self.config.simulation.asset_root.parent / mjcf_path).resolve(),
            task_config.get("task_type", "task"),
            (0.0, 0.0, 0.0),
        )

    def _compose_scene_mjcf(self, task_config: dict[str, Any]) -> Path:
        robot_asset = self._robot_asset(self._current_robot_type)
        robot_path = robot_asset.source
        scene_body_path = self._resolve_task_relative_path(task_config, "scene_body_path")
        robot_tree = ET.parse(robot_path)
        scene_tree = ET.parse(scene_body_path)
        robot_root = robot_tree.getroot()
        scene_root = scene_tree.getroot()

        robot_worldbody = robot_root.find("worldbody")
        scene_worldbody = scene_root.find("worldbody")
        if robot_worldbody is None:
            raise ValueError(f"Robot MJCF has no worldbody: {robot_path}")
        if scene_worldbody is None:
            raise ValueError(f"Task scene body file has no worldbody: {scene_body_path}")

        if robot_asset.base_offset != (0.0, 0.0, 0.0):
            self._offset_worldbody_bodies(robot_worldbody, robot_asset.base_offset)
        for body in list(scene_worldbody):
            robot_worldbody.append(body)

        robot_root.set("model", str(task_config.get("scene_id", "composed_task_scene")))
        self._make_robot_meshdir_absolute(robot_root, robot_path)
        self._ensure_ground_plane(robot_root)

        output_dir = Path("/tmp/simulator_server_scenes")
        output_dir.mkdir(parents=True, exist_ok=True)
        output_path = output_dir / (
            f"{self._current_robot_type}_{task_config.get('task_type', 'task')}_scene.xml"
        )
        robot_tree.write(output_path, encoding="utf-8", xml_declaration=False)
        return output_path

    def _prepare_mjcf_with_ground(
        self,
        mjcf_path: Path,
        task_type: str,
        robot_base_offset: tuple[float, float, float],
    ) -> Path:
        tree = ET.parse(mjcf_path)
        root = tree.getroot()
        worldbody = root.find("worldbody")
        if worldbody is None:
            raise ValueError(f"MJCF has no worldbody: {mjcf_path}")
        if robot_base_offset != (0.0, 0.0, 0.0):
            self._offset_worldbody_bodies(worldbody, robot_base_offset)
        self._make_robot_meshdir_absolute(root, mjcf_path)
        self._ensure_ground_plane(root)

        output_dir = Path("/tmp/simulator_server_scenes")
        output_dir.mkdir(parents=True, exist_ok=True)
        output_path = output_dir / f"{self._current_robot_type}_{task_type}_ground.xml"
        tree.write(output_path, encoding="utf-8", xml_declaration=False)
        return output_path

    def _robot_asset(self, robot_type: str):
        try:
            return self.config.robot_assets[robot_type]
        except KeyError as exc:
            known = ", ".join(sorted(self.config.robot_assets))
            raise ValueError(
                f"Unknown robot_type: {robot_type}. Configured robot types: {known}"
            ) from exc

    def _resolve_task_relative_path(self, task_config: dict[str, Any], key: str) -> Path:
        value = Path(task_config[key])
        if value.is_absolute():
            return value
        config_path = task_config.get("config_path")
        if config_path:
            return (Path(config_path).parent / value).resolve()
        return (self.config.simulation.asset_root.parent / value).resolve()

    @staticmethod
    def _make_robot_meshdir_absolute(robot_root, robot_path: Path) -> None:
        compiler = robot_root.find("compiler")
        if compiler is None:
            compiler = ET.Element("compiler")
            robot_root.insert(0, compiler)
        meshdir = Path(compiler.get("meshdir", ""))
        if not meshdir.is_absolute():
            meshdir = (robot_path.parent / meshdir).resolve()
        compiler.set("meshdir", str(meshdir))

    @staticmethod
    def _offset_body(body, offset: tuple[float, float, float]) -> None:
        raw_pos = body.get("pos", "0 0 0").split()
        pos = [0.0, 0.0, 0.0]
        for index, value in enumerate(raw_pos[:3]):
            pos[index] = float(value)
        pos = [pos[index] + offset[index] for index in range(3)]
        body.set("pos", " ".join(f"{value:.10g}" for value in pos))

    @staticmethod
    def _offset_worldbody_bodies(worldbody, offset: tuple[float, float, float]) -> None:
        for child in list(worldbody):
            if child.tag == "body":
                DmControlRuntime._offset_body(child, offset)

    @staticmethod
    def _ensure_ground_plane(root) -> None:
        worldbody = root.find("worldbody")
        if worldbody is None:
            raise ValueError("MJCF has no worldbody")
        DmControlRuntime._ensure_ground_assets(root)
        for geom in worldbody.iter("geom"):
            if geom.get("name") == "ground":
                geom.attrib.update(_GROUND_GEOM_ATTRIBUTES)
                return
        for geom in worldbody.iter("geom"):
            if geom.get("type") == "plane":
                geom.attrib.update(_GROUND_GEOM_ATTRIBUTES)
                return
        ground = ET.Element("geom", _GROUND_GEOM_ATTRIBUTES)
        worldbody.insert(0, ground)

    @staticmethod
    def _ensure_ground_assets(root) -> None:
        asset = root.find("asset")
        if asset is None:
            asset = ET.Element("asset")
            insert_index = 0
            compiler = root.find("compiler")
            if compiler is not None:
                children = list(root)
                insert_index = children.index(compiler) + 1
            root.insert(insert_index, asset)
        _ensure_asset_child(
            asset,
            "texture",
            "grid",
            {
                "name": "grid",
                "type": "2d",
                "builtin": "checker",
                "width": "512",
                "height": "512",
                "rgb1": ".1 .2 .3",
                "rgb2": ".2 .3 .4",
            },
        )
        _ensure_asset_child(
            asset,
            "material",
            "grid",
            {
                "name": "grid",
                "texture": "grid",
                "texrepeat": "1 1",
                "texuniform": "true",
                "reflectance": ".2",
            },
        )

    @staticmethod
    def _load_physics(mjcf_path: Path):
        from dm_control import mujoco

        return mujoco.Physics.from_xml_path(str(mjcf_path))

    @staticmethod
    def _build_environment(physics, task: TaskAdapter):
        from dm_control.rl import control

        return control.Environment(
            physics,
            task,
            time_limit=float("inf"),
            n_sub_steps=1,
        )

    def _build_actuator_map(self) -> None:
        if self.physics is None:
            self._actuator_ids_by_joint = {}
            return
        actuator_ids_by_joint = {}
        for joint_name in self._control_joint_names:
            actuator_name = f"{joint_name}_position"
            actuator_id = self._name2id(actuator_name, "actuator")
            actuator_ids_by_joint[joint_name] = int(actuator_id)
        self._actuator_ids_by_joint = actuator_ids_by_joint

    def _build_action(self, command: CommandBufferSnapshot) -> np.ndarray:
        if self.physics is None:
            return np.array([], dtype=np.float64)

        action = np.array(self.physics.data.ctrl, dtype=np.float64, copy=True)
        if command.target_positions is None:
            return action

        if len(command.target_positions) != len(self._control_joint_names):
            raise ValueError("command target length does not match control joint names")

        for joint_name, position in zip(
            self._control_joint_names,
            command.target_positions,
            strict=True,
        ):
            actuator_id = self._actuator_ids_by_joint.get(joint_name)
            if actuator_id is None:
                raise ValueError(f"No position actuator for joint: {joint_name}")
            action[actuator_id] = float(position)
        return self._finger_motion.apply(action, self.config.simulation.timestep) if self._finger_motion is not None else action

    def _build_scene_config_from_physics(
        self,
        robot_type: str,
        task_type: str,
        task_config: dict[str, Any],
    ) -> SceneConfigState:
        joint_names = self._control_joint_names + self._additional_feedback_joint_names
        joint_min = []
        joint_max = []

        if self.physics is not None:
            model = self.physics.model
            for name in self._additional_feedback_joint_names:
                joint_id = self._name2id(name, "joint")
                if self._joint_qpos_width(joint_id, int(model.jnt_qposadr[joint_id])) != 1:
                    raise ValueError(f"Feedback joint must have a single position coordinate: {name}")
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
            objects=self._task_object_configs(),
        )

    def _build_placeholder_scene_config(
        self,
        robot_type: str,
        task_type: str,
        task_config: dict[str, Any],
    ) -> SceneConfigState:
        joint_names = self._control_joint_names + self._additional_feedback_joint_names
        return SceneConfigState(
            scene_id=task_config.get("scene_id", task_type),
            task_type=task_type,
            robot_type=robot_type,
            robot_config=RobotConfigState(
                robot_type=robot_type,
                joint_names=joint_names,
                joint_min=[0.0] * len(joint_names),
                joint_max=[0.0] * len(joint_names),
            ),
            objects=self._task_object_configs()
            or [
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
        return self._read_joint_state(
            self._control_joint_names + self._additional_feedback_joint_names
        )

    def _read_joint_state(self, joint_names: list[str]) -> RobotJointState | None:
        if self.physics is None or self.current_scene is None:
            return None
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
        object_poses = []
        for obj in self.current_scene.objects:
            try:
                body_id = self._name2id(obj.body_name, "body")
            except ValueError:
                object_poses.append(ObjectPoseState(object_id=obj.object_id, pose=obj.initial_pose))
                continue
            data = self.physics.data
            position = tuple(float(v) for v in data.xpos[body_id])
            quat_wxyz = [float(v) for v in data.xquat[body_id]]
            rotation = (quat_wxyz[1], quat_wxyz[2], quat_wxyz[3], quat_wxyz[0])
            object_poses.append(
                ObjectPoseState(
                    object_id=obj.object_id,
                    pose=PoseState(position=position, rotation=rotation),
                )
            )
        return object_poses

    def _apply_object_initial_poses(self) -> None:
        if self.physics is None or self.current_scene is None:
            return
        for obj in self.current_scene.objects:
            body_id = self._body_id_or_none(obj.body_name)
            if body_id is None:
                continue
            free_joint_id = self._free_joint_for_body(body_id)
            if free_joint_id is None:
                continue
            self._set_free_joint_pose(free_joint_id, obj.initial_pose)
        if hasattr(self.physics, "forward"):
            self.physics.forward()

    def _body_id_or_none(self, body_name: str) -> int | None:
        try:
            return self._name2id(body_name, "body")
        except ValueError:
            return None

    def _free_joint_for_body(self, body_id: int) -> int | None:
        model = self.physics.model
        joint_start = int(model.body_jntadr[body_id])
        joint_count = int(model.body_jntnum[body_id])
        for joint_id in range(joint_start, joint_start + joint_count):
            qpos_addr = int(model.jnt_qposadr[joint_id])
            if self._joint_qpos_width(joint_id, qpos_addr) == 7:
                return joint_id
        return None

    def _joint_qpos_width(self, joint_id: int, qpos_addr: int) -> int:
        model = self.physics.model
        if joint_id + 1 < int(model.njnt):
            return int(model.jnt_qposadr[joint_id + 1]) - qpos_addr
        return len(self.physics.data.qpos) - qpos_addr

    def _set_free_joint_pose(self, joint_id: int, pose: PoseState) -> None:
        model = self.physics.model
        data = self.physics.data
        qpos_addr = int(model.jnt_qposadr[joint_id])
        qvel_addr = int(model.jnt_dofadr[joint_id])
        data.qpos[qpos_addr : qpos_addr + 3] = pose.position
        data.qpos[qpos_addr + 3 : qpos_addr + 7] = _xyzw_to_wxyz(pose.rotation)
        data.qvel[qvel_addr : qvel_addr + 6] = 0.0

    def _task_object_configs(self) -> list[ObjectConfigState]:
        if self.task is None:
            return []
        objects = []
        for obj in self.task.object_configs():
            initial_pose = obj.get("initial_pose", {}) or {}
            position = initial_pose.get("position", [0.0, 0.0, 0.0])
            rotation = initial_pose.get("rotation", [0.0, 0.0, 0.0, 1.0])
            objects.append(
                ObjectConfigState(
                    object_id=str(obj.get("object_id", "")),
                    semantic_type=str(obj.get("semantic_type", "task_object")),
                    body_name=str(obj.get("body_name", "")),
                    initial_pose=PoseState(
                        position=(float(position[0]), float(position[1]), float(position[2])),
                        rotation=(
                            float(rotation[0]),
                            float(rotation[1]),
                            float(rotation[2]),
                            float(rotation[3]),
                        ),
                    ),
                )
            )
        return objects

    def _sim_time(self) -> float:
        if self.physics is not None:
            return float(self.physics.data.time)
        if self._started_at <= 0:
            return 0.0
        return time.time() - self._started_at


def payload_json(payload: dict[str, Any]) -> str:
    return json.dumps(payload, ensure_ascii=True, sort_keys=True)


def _ensure_asset_child(asset, tag: str, name: str, attributes: dict[str, str]) -> None:
    for child in asset.findall(tag):
        if child.get("name") == name:
            child.attrib.update(attributes)
            return
    asset.append(ET.Element(tag, attributes))


def _xyzw_to_wxyz(quat_xyzw: tuple[float, float, float, float]) -> tuple[float, float, float, float]:
    return (quat_xyzw[3], quat_xyzw[0], quat_xyzw[1], quat_xyzw[2])
