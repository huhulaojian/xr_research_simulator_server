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
from simulator_server.tasks.geometry import axis_from_name, vector3


class InsertBlockTaskAdapter(TaskAdapter):
    def __init__(self, task_config: dict[str, Any]):
        super().__init__("insert_block", task_config)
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
        object_position, object_speed = self._body_state(
            physics,
            str(self.task_config["insert_object_body"]),
        )
        target_position, _ = self._body_state(
            physics,
            str(self.task_config["target_frame_body"]),
        )
        self._evaluate_at(sim_time, object_position, target_position, object_speed)

    def _evaluate_at(
        self,
        sim_time: float,
        object_position: tuple[float, float, float],
        target_position: tuple[float, float, float],
        object_linear_speed: float,
    ) -> None:
        if self.is_paused:
            return
        sim_time = self.trial_time(sim_time)
        elapsed = max(0.0, sim_time - self._started_sim_time)
        time_limit = float(self.task_config.get("time_limit_seconds", 120.0))
        remaining = max(0.0, time_limit - elapsed)

        insertion_axis = axis_from_name(str(self.task_config.get("insertion_axis", "x")))
        lateral_axis = axis_from_name(str(self.task_config.get("lateral_axis", "y")))
        vertical_axis = axis_from_name(str(self.task_config.get("vertical_axis", "z")))
        insertion_sign = float(self.task_config.get("insertion_sign", 1.0))

        offset = tuple(
            float(object_position[i] - target_position[i])
            for i in range(3)
        )
        lateral_error = abs(offset[lateral_axis])
        vertical_error = abs(offset[vertical_axis])
        insertion_depth = insertion_sign * offset[insertion_axis]

        lateral_tolerance = float(self.task_config.get("lateral_tolerance_meters", 0.01))
        vertical_tolerance = float(self.task_config.get("vertical_tolerance_meters", 0.01))
        required_depth = float(self.task_config.get("required_insertion_depth_meters", 0.04))
        required_stable = float(self.task_config.get("required_stable_seconds", 0.3))
        velocity_threshold = float(self.task_config.get("velocity_threshold", 0.02))

        aligned_now = (
            lateral_error <= lateral_tolerance
            and vertical_error <= vertical_tolerance
            and insertion_depth >= required_depth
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
                "lateral_error_m": lateral_error,
                "vertical_error_m": vertical_error,
                "insertion_depth_m": insertion_depth,
                "stable_seconds": stable_seconds,
                "object_linear_speed": object_linear_speed,
            }
        )
        self.task_payload = payload

        if elapsed >= time_limit:
            self._transition(TASK_TIMEOUT, "task_timeout", "insert_block_timeout")
        elif out_of_bounds:
            self._transition(TASK_FAILURE, "task_failure", "insert_block_out_of_bounds")
        elif stable_seconds >= required_stable:
            self._transition(TASK_SUCCESS, "task_success", "insert_block_success")

    def _transition(self, state: str, event_type: str, reason: str) -> None:
        if self._terminal_emitted:
            return
        self.task_state = state
        self.task_payload["reason"] = reason
        self.emit_event(
            TaskEventState(
                event_type=event_type,
                reason=reason,
                target_object_id=str(self.task_config.get("insert_object_id", "")),
                payload=dict(self.task_payload),
            )
        )
        self._terminal_emitted = True

    def _body_state(
        self,
        physics,
        body_name: str,
    ) -> tuple[tuple[float, float, float], float]:
        body_id = _body_id(physics, body_name)
        data = physics.data
        position = tuple(float(v) for v in data.xpos[body_id])
        speed = 0.0
        if hasattr(data, "cvel"):
            speed = float(np.linalg.norm(np.asarray(data.cvel[body_id][3:6], dtype=np.float64)))
        return position, speed


def _point_in_box(position: tuple[float, float, float], box_config: dict[str, Any]) -> bool:
    center = vector3(box_config["center"])
    size = vector3(box_config["size"])
    return all(
        abs(float(position[i]) - center[i]) <= size[i] * 0.5
        for i in range(3)
    )


def _sim_time(physics) -> float:
    return float(getattr(physics.data, "time", 0.0))


def _body_id(physics, body_name: str) -> int:
    if hasattr(physics, "name2id"):
        return int(physics.name2id(body_name, "body"))
    return int(physics.model.name2id(body_name, "body"))
