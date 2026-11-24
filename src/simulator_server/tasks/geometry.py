from __future__ import annotations

from dataclasses import dataclass
import math


@dataclass(frozen=True)
class Footprint:
    center: tuple[float, float]
    size: tuple[float, float]

    @property
    def min_corner(self) -> tuple[float, float]:
        return (
            self.center[0] - self.size[0] * 0.5,
            self.center[1] - self.size[1] * 0.5,
        )

    @property
    def max_corner(self) -> tuple[float, float]:
        return (
            self.center[0] + self.size[0] * 0.5,
            self.center[1] + self.size[1] * 0.5,
        )

    @property
    def area(self) -> float:
        return max(0.0, self.size[0]) * max(0.0, self.size[1])


def projected_footprint(
    position: tuple[float, float, float],
    size: tuple[float, float, float],
    axes: tuple[int, int],
) -> Footprint:
    return Footprint(
        center=(float(position[axes[0]]), float(position[axes[1]])),
        size=(float(size[axes[0]]), float(size[axes[1]])),
    )


def overlap_ratio(subject: Footprint, target: Footprint) -> float:
    subject_min = subject.min_corner
    subject_max = subject.max_corner
    target_min = target.min_corner
    target_max = target.max_corner

    overlap_width = max(
        0.0,
        min(subject_max[0], target_max[0]) - max(subject_min[0], target_min[0]),
    )
    overlap_height = max(
        0.0,
        min(subject_max[1], target_max[1]) - max(subject_min[1], target_min[1]),
    )
    if subject.area <= 0.0:
        return 0.0
    return (overlap_width * overlap_height) / subject.area


def rotated_overlap_ratio(
    subject: Footprint,
    target: Footprint,
    subject_yaw: float,
    target_yaw: float = 0.0,
) -> float:
    """Intersect two oriented rectangles; divide by the subject's area.

    Centers are in world-plane coordinates and sizes in each rectangle's local
    axes. Work in the target frame, then clip against its four axis-aligned edges.
    """
    if subject.area <= 0.0 or target.area <= 0.0:
        return 0.0
    cos_target, sin_target = math.cos(target_yaw), math.sin(target_yaw)
    dx = subject.center[0] - target.center[0]
    dy = subject.center[1] - target.center[1]
    center = (cos_target * dx + sin_target * dy, -sin_target * dx + cos_target * dy)
    angle = subject_yaw - target_yaw
    cos_angle, sin_angle = math.cos(angle), math.sin(angle)
    half_x, half_y = subject.size[0] * 0.5, subject.size[1] * 0.5
    polygon = [
        (center[0] + cos_angle * x - sin_angle * y,
         center[1] + sin_angle * x + cos_angle * y)
        for x, y in ((-half_x, -half_y), (half_x, -half_y),
                     (half_x, half_y), (-half_x, half_y))
    ]
    for axis in (0, 1):
        for sign in (-1, 1):
            bound = target.size[axis] * 0.5
            clipped = []
            previous = polygon[-1]
            previous_distance = sign * previous[axis] - bound
            for current in polygon:
                current_distance = sign * current[axis] - bound
                if (previous_distance <= 0.0) != (current_distance <= 0.0):
                    fraction = previous_distance / (previous_distance - current_distance)
                    clipped.append(tuple(
                        previous[i] + fraction * (current[i] - previous[i]) for i in (0, 1)
                    ))
                if current_distance <= 0.0:
                    clipped.append(current)
                previous, previous_distance = current, current_distance
            polygon = clipped
            if len(polygon) < 3:
                return 0.0
    twice_area = abs(sum(
        first[0] * second[1] - second[0] * first[1]
        for first, second in zip(polygon, polygon[1:] + polygon[:1])
    ))
    return min(1.0, max(0.0, twice_area * 0.5 / subject.area))


def axes_from_names(names: list[str] | tuple[str, str]) -> tuple[int, int]:
    if len(names) != 2:
        raise ValueError("table_plane_axes must contain exactly two axes")
    index_by_name = {"x": 0, "y": 1, "z": 2}
    try:
        return (index_by_name[names[0]], index_by_name[names[1]])
    except KeyError as exc:
        raise ValueError(f"Unknown axis name: {exc.args[0]}") from exc


def axis_from_name(name: str) -> int:
    index_by_name = {"x": 0, "y": 1, "z": 2}
    try:
        return index_by_name[name]
    except KeyError as exc:
        raise ValueError(f"Unknown axis name: {name}") from exc


def vector3(value) -> tuple[float, float, float]:
    if len(value) != 3:
        raise ValueError("Expected a 3D vector")
    return (float(value[0]), float(value[1]), float(value[2]))


def wrap_degrees(angle_degrees: float) -> float:
    return (angle_degrees + 180.0) % 360.0 - 180.0


def rotate_xy(
    vector: tuple[float, float, float],
    yaw_radians: float,
) -> tuple[float, float, float]:
    cos_yaw = math.cos(yaw_radians)
    sin_yaw = math.sin(yaw_radians)
    return (
        vector[0] * cos_yaw - vector[1] * sin_yaw,
        vector[0] * sin_yaw + vector[1] * cos_yaw,
        vector[2],
    )
