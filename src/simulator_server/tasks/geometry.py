from __future__ import annotations

from dataclasses import dataclass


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


def axes_from_names(names: list[str] | tuple[str, str]) -> tuple[int, int]:
    if len(names) != 2:
        raise ValueError("table_plane_axes must contain exactly two axes")
    index_by_name = {"x": 0, "y": 1, "z": 2}
    try:
        return (index_by_name[names[0]], index_by_name[names[1]])
    except KeyError as exc:
        raise ValueError(f"Unknown axis name: {exc.args[0]}") from exc
