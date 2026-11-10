from __future__ import annotations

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
from simulator_server.tasks.geometry import Footprint, axes_from_names, overlap_ratio, projected_footprint


class PickPlaceTaskAdapter(TaskAdapter):
    def __init__(self, task_config: dict[str, Any]):
        super().__init__("pick_place", task_config)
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
        position, speed = self._primary_object_state(physics)
        self._evaluate_at(sim_time, position, speed)

    def _evaluate_at(
        self,
        sim_time: float,
        object_position: tuple[float, float, float],
        object_linear_speed: float,
    ) -> None:
        if self.is_paused:
            return
        sim_time = self.trial_time(sim_time)
        elapsed = max(0.0, sim_time - self._started_sim_time)
        time_limit = float(self.task_config.get("time_limit_seconds", 60.0))
        remaining = max(0.0, time_limit - elapsed)
        table_axes = axes_from_names(tuple(self.task_config.get("table_plane_axes", ["x", "y"])))
        object_size = _vector3(self.task_config.get("primary_object_size", [0.05, 0.05, 0.05]))
        object_footprint = projected_footprint(object_position, object_size, table_axes)
        goal_footprint = _configured_footprint(self.task_config["goal_zone"], table_axes)
        failure_footprint = _configured_footprint(self.task_config["failure_zone"], table_axes)

        overlap = overlap_ratio(object_footprint, goal_footprint)
        failure_overlap = overlap_ratio(object_footprint, failure_footprint)
        required_overlap = float(self.task_config.get("required_overlap_ratio", 0.7))
        velocity_threshold = float(self.task_config.get("velocity_threshold", 0.02))
        required_stable = float(self.task_config.get("required_stable_seconds", 0.25))

        stable_now = overlap >= required_overlap and object_linear_speed <= velocity_threshold
        if stable_now:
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
        payload.update(
            {
                "elapsed_seconds": elapsed,
                "time_limit_seconds": time_limit,
                "remaining_seconds": remaining,
                "overlap_ratio": overlap,
                "failure_overlap_ratio": failure_overlap,
                "stable_seconds": stable_seconds,
                "object_linear_speed": object_linear_speed,
            }
        )
        self.task_payload = payload

        if elapsed >= time_limit:
            self._transition(TASK_TIMEOUT, "task_timeout", "pick_place_timeout")
        elif failure_overlap > 0.0:
            self._transition(TASK_FAILURE, "task_failure", "pick_place_drop_to_table")
        elif stable_seconds >= required_stable:
            self._transition(TASK_SUCCESS, "task_success", "pick_place_success")

    def _transition(self, state: str, event_type: str, reason: str) -> None:
        if self._terminal_emitted:
            return
        self.task_state = state
        self.task_payload["reason"] = reason
        self.emit_event(
            TaskEventState(
                event_type=event_type,
                reason=reason,
                target_object_id=str(self.task_config.get("primary_object_id", "")),
                payload=dict(self.task_payload),
            )
        )
        self._terminal_emitted = True

    def _primary_object_state(self, physics) -> tuple[tuple[float, float, float], float]:
        body_name = str(self.task_config["primary_object_body"])
        body_id = _body_id(physics, body_name)
        data = physics.data
        position = tuple(float(v) for v in data.xpos[body_id])
        speed = 0.0
        if hasattr(data, "cvel"):
            speed = float(np.linalg.norm(np.asarray(data.cvel[body_id][3:6], dtype=np.float64)))
        return position, speed


def _configured_footprint(config: dict[str, Any], axes: tuple[int, int]) -> Footprint:
    center3 = _vector3(config["center"])
    size3 = _vector3(config["size"])
    return projected_footprint(center3, size3, axes)


def _vector3(value: Any) -> tuple[float, float, float]:
    if len(value) != 3:
        raise ValueError("Expected a 3D vector")
    return (float(value[0]), float(value[1]), float(value[2]))


def _sim_time(physics) -> float:
    return float(getattr(physics.data, "time", 0.0))


def _body_id(physics, body_name: str) -> int:
    if hasattr(physics, "name2id"):
        return int(physics.name2id(body_name, "body"))
    return int(physics.model.name2id(body_name, "body"))
