"""Synchronize bounded finger targets without attaching or moving objects."""
from dataclasses import dataclass
import math

import numpy as np


@dataclass(frozen=True)
class FingerMotionConfig:
    closing_velocity: float
    opening_velocity: float
    profile_id: str = "brainco_compliant_grasp_v1"

    @classmethod
    def from_mapping(cls, values):
        if not isinstance(values, dict) or set(values) != {"closing_velocity", "opening_velocity"}:
            raise ValueError("finger_motion requires closing_velocity and opening_velocity")
        for value in values.values():
            if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value) or value <= 0:
                raise ValueError("finger motion velocities must be finite and positive")
        return cls(**values)


class FingerTargetLimiter:
    def __init__(self, configuration, groups, initial_targets):
        self.configuration = configuration
        self.groups = [np.asarray(group, dtype=int) for group in groups if len(group)]
        self.reset(initial_targets)

    def reset(self, targets):
        self.targets = np.asarray(targets, dtype=float).copy()
        self.peak_torque = 0.0

    def apply(self, requested, timestep):
        result = np.asarray(requested, dtype=float).copy()
        for group in self.groups:
            delta = result[group] - self.targets[group]
            limits = np.where(delta >= 0, self.configuration.closing_velocity, self.configuration.opening_velocity) * timestep
            fraction = min(1.0, float(np.min(limits / np.maximum(np.abs(delta), 1e-12))))
            result[group] = self.targets[group] + fraction * delta
            self.targets[group] = result[group]
        return result

    def diagnostics(self, model, data):
        indices = np.concatenate(self.groups)
        self.peak_torque = max(self.peak_torque, float(np.max(np.abs(data.actuator_force[indices]))))
        return {"schema_version": "research_finger_control_v1", "profile_id": self.configuration.profile_id,
                "mode": "physical_compliant_position", "object_attachment": False,
                "closing_velocity_rad_s": self.configuration.closing_velocity,
                "opening_velocity_rad_s": self.configuration.opening_velocity,
                "actuator_torque_limit_nm": float(np.max(np.abs(model.actuator_forcerange[indices]))),
                "closing_torque_limit_nm": float(np.max(model.actuator_forcerange[indices, 1])),
                "minimum_closing_torque_limit_nm": float(np.min(model.actuator_forcerange[indices, 1])),
                "peak_actuator_torque_nm": self.peak_torque}
