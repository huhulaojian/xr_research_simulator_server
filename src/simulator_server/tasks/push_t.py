from __future__ import annotations

import math
from typing import Any

import numpy as np

from simulator_server.tasks.base import (
    TASK_FAILURE,
    TASK_RUNNING,
    TASK_SUCCESS,
    TASK_TIMEOUT,
    TaskAdapter,
    TaskEventState,
)
from simulator_server.tasks.geometry import (
    axes_from_names,
    overlap_ratio,
    projected_footprint,
    rotate_xy,
    vector3,
    wrap_degrees,
)


class PushTTaskAdapter(TaskAdapter):
    def __init__(self, task_config: dict[str, Any]):
        super().__init__("push_t", task_config)
        self._started_sim_time = 0.0
        self._stable_started_sim_time: float | None = None
        self._terminal_emitted = False

    def reset(self, trial_context: dict[str, Any], random_seed: int) -> None:
        super().reset(trial_context, random_seed)
        self._started_sim_time = 0.0
        self._stable_started_sim_time = None
        self._terminal_emitted = False

    def start_trial(self, sim_time: float) -> None:
        super().start_trial(sim_time)
        self._started_sim_time = sim_time
        self._stable_started_sim_time = None

    def initialize_episode(self, physics) -> None:
        joint_name = self.task_config.get("push_object_freejoint")
        if not joint_name:
            return
        joint_id = _joint_id(physics, str(joint_name))
        qpos_addr = int(physics.model.jnt_qposadr[joint_id])
        qvel_addr = int(physics.model.jnt_dofadr[joint_id])
        initial_position = vector3(self.task_config["initial_pose"]["position"])
        target_yaw = float(self.task_config["target_pose"].get("yaw_degrees", 0.0))
        yaw_offset = float(self.task_config.get("initial_yaw_offset_degrees", 90.0))
        yaw = math.radians(target_yaw + yaw_offset)
        physics.data.qpos[qpos_addr : qpos_addr + 3] = initial_position
        physics.data.qpos[qpos_addr + 3 : qpos_addr + 7] = _quat_wxyz_from_yaw(yaw)
        physics.data.qvel[qvel_addr : qvel_addr + 6] = 0.0

    def after_step(self, physics) -> None:
        if self.task_state != TASK_RUNNING:
            return
        sim_time = _sim_time(physics)
        object_position, object_yaw, object_speed = self._object_state(physics)
        self._evaluate_at(sim_time, object_position, object_yaw, object_speed)

    def _evaluate_at(
        self,
        sim_time: float,
        object_position: tuple[float, float, float],
        object_yaw_radians: float,
        object_linear_speed: float,
    ) -> None:
        elapsed = max(0.0, sim_time - self._started_sim_time)
        time_limit = float(self.task_config.get("time_limit_seconds", 120.0))
        remaining = max(0.0, time_limit - elapsed)

        table_axes = axes_from_names(tuple(self.task_config.get("table_plane_axes", ["x", "y"])))
        target_position = vector3(self.task_config["target_pose"]["position"])
        target_yaw_degrees = float(self.task_config["target_pose"].get("yaw_degrees", 0.0))
        object_yaw_degrees = math.degrees(object_yaw_radians)

        position_error = math.dist(
            [object_position[table_axes[0]], object_position[table_axes[1]]],
            [target_position[table_axes[0]], target_position[table_axes[1]]],
        )
        yaw_error = abs(wrap_degrees(object_yaw_degrees - target_yaw_degrees))
        horizontal_overlap = self._part_overlap("horizontal", object_position, object_yaw_radians)
        vertical_overlap = self._part_overlap("vertical", object_position, object_yaw_radians)

        position_tolerance = float(self.task_config.get("position_tolerance_meters", 0.01))
        yaw_tolerance = float(self.task_config.get("yaw_tolerance_degrees", 5.0))
        required_overlap = float(self.task_config.get("required_part_overlap_ratio", 0.75))
        required_stable = float(self.task_config.get("required_stable_seconds", 0.2))
        velocity_threshold = float(self.task_config.get("velocity_threshold", 0.02))

        aligned_now = (
            position_error <= position_tolerance
            and yaw_error <= yaw_tolerance
            and horizontal_overlap >= required_overlap
            and vertical_overlap >= required_overlap
            and object_linear_speed <= velocity_threshold
        )
        if aligned_now:
            if self._stable_started_sim_time is None:
                self._stable_started_sim_time = sim_time
        else:
            self._stable_started_sim_time = None
        stable_seconds = (
            0.0
            if self._stable_started_sim_time is None
            else max(0.0, sim_time - self._stable_started_sim_time)
        )

        out_of_bounds = _point_in_box(object_position, self.task_config["failure_zone"])
        payload = dict(self.task_payload)
        payload.update(
            {
                "elapsed_seconds": elapsed,
                "time_limit_seconds": time_limit,
                "remaining_seconds": remaining,
                "position_error_m": position_error,
                "yaw_error_deg": yaw_error,
                "horizontal_overlap_ratio": horizontal_overlap,
                "vertical_overlap_ratio": vertical_overlap,
                "stable_seconds": stable_seconds,
                "object_linear_speed": object_linear_speed,
            }
        )
        self.task_payload = payload

        if elapsed >= time_limit:
            self._transition(TASK_TIMEOUT, "task_timeout", "push_t_timeout")
        elif out_of_bounds:
            self._transition(TASK_FAILURE, "task_failure", "push_t_out_of_bounds")
        elif stable_seconds >= required_stable:
            self._transition(TASK_SUCCESS, "task_success", "push_t_success")

    def _part_overlap(
        self,
        part_name: str,
        object_position: tuple[float, float, float],
        object_yaw_radians: float,
    ) -> float:
        table_axes = axes_from_names(tuple(self.task_config.get("table_plane_axes", ["x", "y"])))
        part_config = self.task_config["parts"][part_name]
        target_config = self.task_config["target_parts"][part_name]
        local_center = vector3(part_config["local_center"])
        rotated_center = rotate_xy(local_center, object_yaw_radians)
        part_center = tuple(
            object_position[i] + rotated_center[i]
            for i in range(3)
        )
        part_footprint = projected_footprint(
            part_center,
            vector3(part_config["size"]),
            table_axes,
        )
        target_footprint = projected_footprint(
            vector3(target_config["center"]),
            vector3(target_config["size"]),
            table_axes,
        )
        return overlap_ratio(part_footprint, target_footprint)

    def _transition(self, state: str, event_type: str, reason: str) -> None:
        if self._terminal_emitted:
            return
        self.task_state = state
        self.task_payload["reason"] = reason
        self.emit_event(
            TaskEventState(
                event_type=event_type,
                reason=reason,
                target_object_id=str(self.task_config.get("push_object_id", "")),
                payload=dict(self.task_payload),
            )
        )
        self._terminal_emitted = True

    def _object_state(self, physics) -> tuple[tuple[float, float, float], float, float]:
        body_id = _body_id(physics, str(self.task_config["push_object_body"]))
        data = physics.data
        position = tuple(float(v) for v in data.xpos[body_id])
        yaw = _yaw_from_quat_wxyz(data.xquat[body_id])
        speed = 0.0
        if hasattr(data, "cvel"):
            speed = float(np.linalg.norm(np.asarray(data.cvel[body_id][3:6], dtype=np.float64)))
        return position, yaw, speed


def _point_in_box(position: tuple[float, float, float], box_config: dict[str, Any]) -> bool:
    center = vector3(box_config["center"])
    size = vector3(box_config["size"])
    return all(
        abs(float(position[i]) - center[i]) <= size[i] * 0.5
        for i in range(3)
    )


def _quat_wxyz_from_yaw(yaw_radians: float) -> tuple[float, float, float, float]:
    return (math.cos(yaw_radians * 0.5), 0.0, 0.0, math.sin(yaw_radians * 0.5))


def _yaw_from_quat_wxyz(quat_wxyz) -> float:
    w = float(quat_wxyz[0])
    x = float(quat_wxyz[1])
    y = float(quat_wxyz[2])
    z = float(quat_wxyz[3])
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def _sim_time(physics) -> float:
    return float(getattr(physics.data, "time", 0.0))


def _body_id(physics, body_name: str) -> int:
    if hasattr(physics, "name2id"):
        return int(physics.name2id(body_name, "body"))
    return int(physics.model.name2id(body_name, "body"))


def _joint_id(physics, joint_name: str) -> int:
    if hasattr(physics, "name2id"):
        return int(physics.name2id(joint_name, "joint"))
    return int(physics.model.name2id(joint_name, "joint"))
