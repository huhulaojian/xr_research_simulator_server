from __future__ import annotations

import time
from dataclasses import dataclass, field
from typing import Any


@dataclass(frozen=True)
class SimulationEvent:
    trial_id: str
    sequence: int
    sim_time: float
    timestamp_utc_ms: int
    event_type: str
    reason: str = ""
    actor_id: str = ""
    target_object_id: str = ""
    payload: dict[str, Any] = field(default_factory=dict)


def utc_now_ms() -> int:
    return int(time.time() * 1000)
