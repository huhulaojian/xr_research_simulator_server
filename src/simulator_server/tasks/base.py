from __future__ import annotations

from dataclasses import dataclass, field
from typing import Any

import numpy as np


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


class _DmControlTaskCompatibility:
    def __init__(self, random=None):
        self._random = np.random.RandomState(random)

    def action_spec(self, physics):
        try:
            from dm_control import mujoco
        except ImportError:
            return None
        return mujoco.action_spec(physics)

    def before_step(self, action, physics) -> None:
        if hasattr(physics, "set_control"):
            physics.set_control(action)
        elif hasattr(physics, "data"):
            physics.data.ctrl[:] = action

    def after_step(self, physics) -> None:
        return None

    def get_observation(self, physics) -> dict[str, Any]:
        return {}

    def get_reward(self, physics) -> float:
        return 0.0

    def get_termination(self, physics) -> float | None:
        return None

    def initialize_episode(self, physics) -> None:
        return None


class TaskAdapter(_DmControlTaskCompatibility):
    def __init__(self, task_type: str, task_config: dict[str, Any]):
        super().__init__(random=None)
        self.task_type = task_type
        self.task_config = task_config
        self.task_state: TaskState = TASK_NOT_STARTED
        self.task_payload: dict[str, Any] = {}
        self._events: list[TaskEventState] = []

    def scene_path(self) -> str:
        return str(self.task_config.get("mjcf_path", ""))

    def reset(self, trial_context: dict[str, Any], random_seed: int) -> None:
        self._random = np.random.RandomState(random_seed)
        self.task_state = TASK_NOT_STARTED
        self.task_payload = {
            "random_seed": random_seed,
            "trial_id": trial_context.get("trial_id", ""),
        }
        self._events.clear()

    def start_trial(self, sim_time: float) -> None:
        self.task_state = TASK_RUNNING
        self.task_payload["started_sim_time"] = sim_time

    def stop_trial(self, sim_time: float, reason: str) -> None:
        if self.task_state not in {TASK_SUCCESS, TASK_FAILURE, TASK_TIMEOUT}:
            self.task_state = TASK_ABORTED
            self.task_payload["reason"] = reason
            self.task_payload["stopped_sim_time"] = sim_time

    def object_configs(self) -> list[dict[str, Any]]:
        return list(self.task_config.get("objects", []))

    def get_observation(self, physics) -> dict[str, Any]:
        return {}

    def get_reward(self, physics) -> float:
        return 0.0

    def get_termination(self, physics) -> float | None:
        return None

    def evaluate(self) -> tuple[TaskState, dict[str, Any]]:
        return self.task_state, dict(self.task_payload)

    def emit_event(self, event: TaskEventState) -> None:
        self._events.append(event)

    def drain_events(self) -> list[TaskEventState]:
        events = self._events
        self._events = []
        return events
