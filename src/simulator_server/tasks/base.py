from __future__ import annotations

from dataclasses import dataclass, field
from typing import Any

from simulator_server.runtime.base import SimulationFrame


TaskState = str

TASK_NOT_STARTED: TaskState = "not_started"
TASK_RUNNING: TaskState = "running"
TASK_SUCCESS: TaskState = "success"
TASK_FAILURE: TaskState = "failure"
TASK_ABORTED: TaskState = "aborted"
TASK_TIMEOUT: TaskState = "timeout"


@dataclass(frozen=True)
class TaskEventState:
    event_type: str
    reason: str = ""
    actor_id: str = ""
    target_object_id: str = ""
    payload: dict[str, Any] = field(default_factory=dict)


class TaskAdapter:
    def __init__(self, task_type: str, task_config: dict[str, Any]):
        self.task_type = task_type
        self.task_config = task_config
        self.task_state: TaskState = TASK_NOT_STARTED
        self.task_payload: dict[str, Any] = {}
        self._events: list[TaskEventState] = []

    def scene_path(self) -> str:
        return str(self.task_config.get("mjcf_path", ""))

    def reset(self, trial_context: dict[str, Any], random_seed: int) -> None:
        self.task_state = TASK_RUNNING
        self.task_payload = {
            "random_seed": random_seed,
            "trial_id": trial_context.get("trial_id", ""),
        }
        self._events.clear()

    def before_step(self, context: dict[str, Any]) -> None:
        return None

    def after_step(self, frame: SimulationFrame) -> None:
        return None

    def evaluate(self, frame: SimulationFrame) -> tuple[TaskState, dict[str, Any]]:
        return self.task_state, dict(self.task_payload)

    def emit_event(self, event: TaskEventState) -> None:
        self._events.append(event)

    def drain_events(self) -> list[TaskEventState]:
        events = self._events
        self._events = []
        return events
