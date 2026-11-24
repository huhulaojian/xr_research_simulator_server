from __future__ import annotations

from typing import Any

import numpy as np
import mujoco

from simulator_server.tasks.base import (
    TASK_FAILURE,
    TASK_RUNNING,
    TASK_SUCCESS,
    TASK_TIMEOUT,
    TaskAdapter,
    TaskEventState,
)
from simulator_server.tasks.drop import DropDetector
from simulator_server.tasks.geometry import axis_from_name


class InsertBlockTaskAdapter(TaskAdapter):
    def __init__(self, task_config: dict[str, Any]):
        super().__init__("insert_block", task_config)
        self._started_sim_time = 0.0
        self._stable_started_sim_time: float | None = None
        self._terminal_emitted = False
        self._receiver_drop_detector = DropDetector(task_config.get("receiver_drop_failure"))
        self._grasp_model = None
        self._grasp_geoms = {}
        self._bimanual_grasp_seen = False

    def reset(self, trial_context: dict[str, Any], random_seed: int) -> None:
        super().reset(trial_context, random_seed)
        self._started_sim_time = 0.0
        self._stable_started_sim_time = None
        self._terminal_emitted = False
        self._receiver_drop_detector.reset()
        self._bimanual_grasp_seen = False

    def start_trial(self, sim_time: float) -> None:
        super().start_trial(sim_time)
        self._started_sim_time = sim_time
        self._stable_started_sim_time = None
        self._receiver_drop_detector.reset()
        self._bimanual_grasp_seen = False

    def after_step(self, physics) -> None:
        self._sync_target_frame(physics)
        if self.is_paused or self.task_state != TASK_RUNNING:
            return
        sim_time = _sim_time(physics)
        object_position, object_speed = self._body_state(
            physics,
            str(self.task_config["insert_object_body"]),
        )
        target_position, _ = self._body_state(physics, self.task_config["target_frame_body"])
        self._evaluate_at(
            sim_time, object_position, target_position, object_speed,
            target_rotation=self._body_rotation(physics, self.task_config["target_frame_body"]),
            object_rotation=self._body_rotation(physics, self.task_config["insert_object_body"]),
            left_receiver_held=self._held_by(
                physics, self.task_config.get("receiver_body", "receiver"), "left",
            ),
            right_object_held=self._held_by(physics, self.task_config["insert_object_body"], "right"),
            drop_heights=self._drop_detector.heights(physics),
            object_ground_contact=self._drop_detector.ground_contact(physics),
            receiver_drop_heights=self._receiver_drop_detector.heights(physics),
            receiver_ground_contact=self._receiver_drop_detector.ground_contact(physics),
        )

    def _evaluate_at(
        self,
        sim_time: float,
        object_position: tuple[float, float, float],
        target_position: tuple[float, float, float],
        object_linear_speed: float,
        *,
        target_rotation: np.ndarray | None = None,
        object_rotation: np.ndarray | None = None,
        left_receiver_held: bool = False,
        right_object_held: bool = False,
        drop_heights: tuple[float, float] | None = None,
        object_ground_contact: bool = False,
        receiver_drop_heights: tuple[float, float] | None = None,
        receiver_ground_contact: bool = False,
    ) -> None:
        if self.is_paused or self.task_state != TASK_RUNNING:
            return
        self._bimanual_grasp_seen |= left_receiver_held and right_object_held
        sim_time = self.trial_time(sim_time)
        dropped = self._drop_detector.update(
            sim_time, drop_heights, ground_contact=object_ground_contact,
        )
        receiver_dropped = self._receiver_drop_detector.update(
            sim_time, receiver_drop_heights, ground_contact=receiver_ground_contact,
        )
        elapsed = max(0.0, sim_time - self._started_sim_time)
        time_limit = float(self.task_config.get("time_limit_seconds", 120.0))
        remaining = max(0.0, time_limit - elapsed)

        insertion_axis = axis_from_name(str(self.task_config.get("insertion_axis", "x")))
        lateral_axis = axis_from_name(str(self.task_config.get("lateral_axis", "y")))
        vertical_axis = axis_from_name(str(self.task_config.get("vertical_axis", "z")))
        insertion_sign = float(self.task_config.get("insertion_sign", 1.0))

        target_rotation = np.eye(3) if target_rotation is None else target_rotation
        object_rotation = np.eye(3) if object_rotation is None else object_rotation
        offset = target_rotation.T @ (np.asarray(object_position) - np.asarray(target_position))
        lateral_error = float(abs(offset[lateral_axis]))
        vertical_error = float(abs(offset[vertical_axis]))
        center_depth = float(insertion_sign * offset[insertion_axis])
        # Both ends of the symmetric peg are insertable; axial roll is unrestricted.
        axis_dot = abs(float(target_rotation[:, insertion_axis] @ object_rotation[:, insertion_axis]))
        axis_error = float(np.degrees(np.arccos(np.clip(axis_dot, 0.0, 1.0))))
        insertion_depth = center_depth
        radial_error = float(np.hypot(lateral_error, vertical_error))
        bore_fit = True
        bore_axis_error = radial_error
        if self.task_config.get("insertion_depth_reference") == "tip":
            half_length = float(self.task_config["insert_object_length"]) / 2
            direction = target_rotation.T @ object_rotation[:, insertion_axis]
            if direction[insertion_axis] * insertion_sign < 0:
                direction = -direction
            insertion_depth += half_length * axis_dot
            if axis_dot < 1e-9:
                bore_fit = False
            else:
                # Evaluate the finite cylinder section actually inside the bore.
                # An extrapolated mouth cross-section is not part of a fully
                # inserted cylinder whose tail has already passed the entrance.
                inside_start = max(0.0, center_depth - half_length * axis_dot)
                inside_end = min(insertion_depth, float(self.task_config.get("bore_length_meters", float("inf"))))
                endpoints = [offset + direction * (insertion_sign * depth - offset[insertion_axis]) / direction[insertion_axis]
                             for depth in (inside_start, inside_end)]
                bore_axis_error = max(float(np.linalg.norm(point[[lateral_axis, vertical_axis]]))
                                      for point in endpoints)
                available = (float(self.task_config["bore_radius_meters"])
                             - float(self.task_config["insert_object_radius"]) / axis_dot
                             - float(self.task_config.get("fit_clearance_meters", 0))
                             + float(self.task_config.get("fit_contact_tolerance_meters", 0)))
                bore_fit = inside_end >= inside_start and bore_axis_error <= available + 1e-12

        lateral_tolerance = float(self.task_config.get("lateral_tolerance_meters", 0.015))
        vertical_tolerance = float(self.task_config.get("vertical_tolerance_meters", 0.02))
        required_depth = float(self.task_config.get("required_insertion_depth_meters", 0.03))
        required_stable = float(self.task_config.get("required_stable_seconds", 0.3))
        maximum_depth = float(self.task_config.get("maximum_insertion_depth_meters", 0.09))
        axis_tolerance = float(self.task_config.get("axis_tolerance_degrees", 15.0))
        bimanual_held = left_receiver_held and right_object_held
        round_insertion = self.task_config.get("insertion_depth_reference") == "tip"
        grasp_satisfied = bimanual_held if self.task_config.get("require_grasp_during_hold", True) else self._bimanual_grasp_seen
        contact_tolerance = float(self.task_config.get("fit_contact_tolerance_meters", 0)) if round_insertion else 0

        # Allow floating-point roundoff when subtracting world positions at a boundary.
        aligned_now = (
            not self._drop_detector.below_threshold
            and not self._receiver_drop_detector.below_threshold
            and not object_ground_contact and not receiver_ground_contact
            and (round_insertion or (lateral_error <= lateral_tolerance + 1e-12 and vertical_error <= vertical_tolerance + 1e-12))
            and insertion_depth >= required_depth - 1e-12
            and insertion_depth <= maximum_depth + contact_tolerance + 1e-12
            and (round_insertion or axis_error <= axis_tolerance + 1e-12)
            and bore_fit
            and (not self.task_config.get("require_bimanual_grasp", False) or grasp_satisfied)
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
        payload.update({
            "receiver_" + key.removeprefix("object_"): value
            for key, value in self._receiver_drop_detector.metrics.items()
        })
        payload.update(
            {
                "elapsed_seconds": elapsed,
                "time_limit_seconds": time_limit,
                "remaining_seconds": remaining,
                "lateral_error_m": lateral_error,
                "vertical_error_m": vertical_error,
                "insertion_depth_m": insertion_depth,
                "center_depth_m": center_depth,
                "radial_error_m": radial_error,
                "bore_axis_error_m": bore_axis_error,
                "bore_fit": bore_fit,
                "stable_seconds": stable_seconds,
                "object_linear_speed": object_linear_speed,
                "axis_error_degrees": axis_error,
                "left_receiver_held": left_receiver_held,
                "right_object_held": right_object_held,
                "bimanual_held": bimanual_held,
                "bimanual_grasp_seen": self._bimanual_grasp_seen,
                "grasp_satisfied": grasp_satisfied,
                "success_rule_version": self.task_config.get("success_rule_version", "legacy"),
            }
        )
        self.task_payload = payload

        if elapsed >= time_limit:
            self._transition(TASK_TIMEOUT, "task_timeout", "insert_block_timeout")
        elif dropped:
            self._transition(TASK_FAILURE, "task_failure", "insert_block_object_dropped")
        elif receiver_dropped:
            self._transition(TASK_FAILURE, "task_failure", "insert_block_receiver_dropped")
        elif aligned_now and stable_seconds >= required_stable:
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
                target_object_id=str(
                    self.task_config.get("receiver_object_id", "receiver")
                    if reason == "insert_block_receiver_dropped"
                    else self.task_config.get("insert_object_id", "")
                ),
                payload=dict(self.task_payload),
            )
        )
        self._terminal_emitted = True

    @staticmethod
    def _body_rotation(physics, body_name: str) -> np.ndarray:
        return np.asarray(physics.data.xmat[_body_id(physics, body_name)]).reshape(3, 3)

    def initialize_episode(self, physics) -> None:
        self._sync_target_frame(physics)

    def _sync_target_frame(self, physics) -> None:
        """Update only the independent, geometry-free mouth reference body.

        Judgement, rear-grip checks and existing state export then read the same
        pose. Kinematics refreshes derived transforms without stepping physics,
        changing contacts, or constraining either free task object.
        """
        offset = self.task_config.get("target_frame_offset")
        if offset is None:
            return
        receiver = _body_id(physics, self.task_config["receiver_body"])
        target = _body_id(physics, self.task_config["target_frame_body"])
        rotation = np.asarray(physics.data.xmat[receiver]).reshape(3, 3)
        physics.model.body_pos[target] = physics.data.xpos[receiver] + rotation @ np.asarray(offset)
        physics.model.body_quat[target] = physics.data.xquat[receiver]
        mujoco.mj_kinematics(physics.model.ptr, physics.data.ptr)

    def _held_by(self, physics, body_name: str, side: str) -> bool:
        """Require active contact with opposing digits, rather than palm proximity.

        BrainCo uses thumb versus fingers; F90 uses its two opposing jaw pads.
        This observes physical contacts only and never attaches or moves objects.
        """
        model = physics.model
        if self._grasp_model is not model:
            self._grasp_model = model
            self._grasp_geoms = {}
            for hand in ("left", "right"):
                opposing = (set(), set())
                for geom in range(model.ngeom):
                    name = model.id2name(int(model.geom_bodyid[geom]), "body") or ""
                    if any(name.startswith(hand + "_" + digit) for digit in (
                        "thumb", "Follower_1", "Support_1",
                    )):
                        opposing[0].add(geom)
                    elif any(name.startswith(hand + "_" + digit) for digit in (
                        "index", "middle", "ring", "pinky", "Follower_2", "Support_2",
                    )):
                        opposing[1].add(geom)
                self._grasp_geoms[hand] = opposing
        body_id = _body_id(physics, body_name)
        grip_start = self.task_config.get("receiver_grip_min_depth_meters")
        rear_grip = (grip_start is not None and side == "left"
                     and body_name == self.task_config.get("receiver_body", "receiver"))
        if rear_grip:
            target_id = _body_id(physics, self.task_config["target_frame_body"])
            target_position = np.asarray(physics.data.xpos[target_id])
            target_rotation = np.asarray(physics.data.xmat[target_id]).reshape(3, 3)
            insertion_axis = axis_from_name(self.task_config.get("insertion_axis", "x"))
        touched = set()
        for contact in physics.data.contact[:physics.data.ncon]:
            if contact.dist > 0.0 or contact.efc_address < 0:
                continue
            first, second = int(contact.geom1), int(contact.geom2)
            if rear_grip:
                local = target_rotation.T @ (np.asarray(contact.pos) - target_position)
                if local[insertion_axis] * self.task_config.get("insertion_sign", 1) < grip_start:
                    continue
            if model.geom_bodyid[first] == body_id:
                touched.add(second)
            if model.geom_bodyid[second] == body_id:
                touched.add(first)
        return all(bool(touched & group) for group in self._grasp_geoms[side])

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


def _sim_time(physics) -> float:
    return float(getattr(physics.data, "time", 0.0))


def _body_id(physics, body_name: str) -> int:
    if hasattr(physics, "name2id"):
        return int(physics.name2id(body_name, "body"))
    return int(physics.model.name2id(body_name, "body"))
