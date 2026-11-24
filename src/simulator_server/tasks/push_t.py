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
    projected_footprint,
    rotate_xy,
    rotated_overlap_ratio,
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

    def after_step(self, physics) -> None:
        if self.task_state != TASK_RUNNING:
            return
        sim_time = _sim_time(physics)
        object_position, object_yaw, object_speed = self._object_state(physics)
        self._evaluate_at(
            sim_time, object_position, object_yaw, object_speed,
            drop_heights=self._drop_detector.heights(physics),
            object_ground_contact=self._drop_detector.ground_contact(physics),
        )

    def _evaluate_at(
        self,
        sim_time: float,
        object_position: tuple[float, float, float],
        object_yaw_radians: float,
        object_linear_speed: float,
        *,
        drop_heights: tuple[float, float] | None = None,
        object_ground_contact: bool = False,
    ) -> None:
        if self.is_paused or self.task_state != TASK_RUNNING:
            return
        sim_time = self.trial_time(sim_time)
        dropped = self._drop_detector.update(
            sim_time, drop_heights, ground_contact=object_ground_contact,
        )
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

        required_overlap = float(self.task_config.get("required_part_overlap_ratio", 0.65))
        required_stable = float(self.task_config.get("required_stable_seconds", 0.2))

        # Both parts must pass independently; allow only polygon arithmetic roundoff.
        aligned_now = (
            not self._drop_detector.below_threshold
            and min(horizontal_overlap, vertical_overlap) >= required_overlap - 1e-12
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

        payload = dict(self.task_payload)
        payload.update(self._drop_detector.metrics)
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
        elif dropped:
            self._transition(TASK_FAILURE, "task_failure", "push_t_object_dropped")
        elif aligned_now and stable_seconds >= required_stable:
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
        target_yaw = math.radians(float(self.task_config["target_pose"].get("yaw_degrees", 0.0)))
        return rotated_overlap_ratio(
            part_footprint, target_footprint, object_yaw_radians, target_yaw,
        )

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

