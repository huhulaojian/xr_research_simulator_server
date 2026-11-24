from __future__ import annotations

from typing import Any

import numpy as np
from mujoco import mjtGeom


class DropDetector:
    """Fail on actual ground contact or a sustained drop below the table."""

    def __init__(self, config: dict[str, Any] | None):
        self.config = config
        self.reset()

    def reset(self) -> None:
        self._started_at: float | None = None
        self.below_threshold = False
        self.metrics: dict[str, Any] = {}

    def heights(self, physics) -> tuple[float, float] | None:
        if self.config is None:
            return None

        def top(name: str) -> float:
            lookup = physics if hasattr(physics, "name2id") else physics.model
            geom = int(lookup.name2id(name, "geom"))
            rotation = np.asarray(physics.data.geom_xmat[geom]).reshape(3, 3)
            kind = int(physics.model.geom_type[geom])
            size = physics.model.geom_size[geom]
            if kind == int(mjtGeom.mjGEOM_BOX):
                half_height = np.dot(np.abs(rotation[2]), size)
            elif kind == int(mjtGeom.mjGEOM_CYLINDER):
                axial = abs(float(rotation[2, 2]))
                half_height = size[1] * axial + size[0] * np.sqrt(max(0.0, 1 - axial**2))
            else:
                raise ValueError(f"Drop detection requires a box or cylinder geom: {name}")
            return float(physics.data.geom_xpos[geom][2] + half_height)

        return (
            max(top(name) for name in self.config["object_geoms"]),
            top(self.config["table_geom"]),
        )

    def ground_contact(self, physics) -> bool:
        if self.config is None or not self.config.get("ground_geom"):
            return False
        lookup = physics if hasattr(physics, "name2id") else physics.model
        ground = int(lookup.name2id(self.config["ground_geom"], "geom"))
        objects = {int(lookup.name2id(name, "geom")) for name in self.config["object_geoms"]}
        for contact in physics.data.contact[:physics.data.ncon]:
            # Margin-only proximity and inactive contact constraints are not touching.
            if contact.dist > 0.0 or contact.efc_address < 0:
                continue
            first, second = int(contact.geom1), int(contact.geom2)
            if (first == ground and second in objects) or (
                second == ground and first in objects
            ):
                return True
        return False

    def update(
        self, trial_time: float, heights: tuple[float, float] | None,
        *, ground_contact: bool = False,
    ) -> bool:
        if self.config is None:
            self.reset()
            return False
        if heights is None:
            self.reset()
            self.metrics = {"object_ground_contact": ground_contact}
            return ground_contact
        object_top, table_top = heights
        threshold = table_top - float(self.config.get("clearance_meters", 0.05))
        # A touching boundary is not below it; ignore subtraction roundoff.
        self.below_threshold = object_top < threshold - 1e-12
        if not self.below_threshold:
            self._started_at = None
        elif self._started_at is None:
            self._started_at = trial_time
        duration = 0.0 if self._started_at is None else max(0.0, trial_time - self._started_at)
        self.metrics = {
            "object_ground_contact": ground_contact,
            "object_top_height_m": object_top,
            "table_top_height_m": table_top,
            "drop_height_threshold_m": threshold,
            "drop_below_threshold": self.below_threshold,
            "drop_seconds": duration,
        }
        return ground_contact or (self.below_threshold and duration >= float(
            self.config.get("required_seconds", 0.2)
        ) - 1e-12)
