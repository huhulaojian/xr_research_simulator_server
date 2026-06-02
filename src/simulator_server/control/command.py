from __future__ import annotations

from dataclasses import dataclass


@dataclass(frozen=True)
class JointPositionCommand:
    joint_names: list[str]
    positions: list[float]
    received_monotonic: float


@dataclass(frozen=True)
class CommandBufferSnapshot:
    target_positions: list[float] | None
    stale: bool
    teleoperation_enabled: bool
    last_received_monotonic: float | None
    last_reject_reason: str
