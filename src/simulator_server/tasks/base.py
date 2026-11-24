from __future__ import annotations

from dataclasses import dataclass, field
from typing import Any

import numpy as np
from dm_control.rl.control import Task as DmControlTask

from simulator_server.tasks.drop import DropDetector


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


class TaskAdapter(DmControlTask):
    def __init__(self, task_type: str, task_config: dict[str, Any]):
        self._random = np.random.RandomState(None)
        self.task_type = task_type
        self.task_config = task_config
        self._drop_detector = DropDetector(task_config.get("drop_failure"))
        self.task_state: TaskState = TASK_NOT_STARTED
        self.task_payload: dict[str, Any] = {}
        self._events: list[TaskEventState] = []
        self._paused_at: float | None = None
        self._paused_seconds = 0.0

    def scene_path(self) -> str:
        return str(self.task_config.get("mjcf_path", ""))

    def reset(self, trial_context: dict[str, Any], random_seed: int) -> None:
        self._drop_detector.reset()
        self._random = np.random.RandomState(random_seed)
        self.task_state = TASK_NOT_STARTED
        self.task_payload = {
            "random_seed": random_seed,
            "trial_id": trial_context.get("trial_id", ""),
        }
        self._events.clear()
        self._paused_at = None
        self._paused_seconds = 0.0

    def start_trial(self, sim_time: float) -> None:
        self._drop_detector.reset()
        self._paused_at = None
        self._paused_seconds = 0.0
        self.task_state = TASK_RUNNING
        self.task_payload["started_sim_time"] = sim_time
        self.task_payload["paused"] = False

    @property
    def is_paused(self) -> bool:
        return self._paused_at is not None

    def set_paused(self, sim_time: float, paused: bool) -> None:
        if self.task_state != TASK_RUNNING:
            raise ValueError("Only a running task can pause or resume")
        if paused == self.is_paused:
            return
        if paused:
            self._paused_at = sim_time
        else:
            self._paused_seconds += max(0.0, sim_time - self._paused_at)
            self._paused_at = None
        self.task_payload["paused"] = paused
        self.emit_event(TaskEventState("task_paused" if paused else "task_resumed"))

    def trial_time(self, sim_time: float) -> float:
        """A clock shared by timeout and stable-success checks, excluding pauses."""
        return (self._paused_at if self.is_paused else sim_time) - self._paused_seconds

    def stop_trial(self, sim_time: float, reason: str) -> None:
        if self.task_state not in {TASK_SUCCESS, TASK_FAILURE, TASK_TIMEOUT}:
            self.task_state = TASK_ABORTED
            self.task_payload["reason"] = reason
            self.task_payload["stopped_sim_time"] = sim_time

    def object_configs(self) -> list[dict[str, Any]]:
        return list(self.task_config.get("objects", []))

    def initialize_episode(self, physics) -> None:
        return None

    def action_spec(self, physics):
        from dm_control import mujoco

        return mujoco.action_spec(physics)

    def before_step(self, action, physics) -> None:
        physics.set_control(action)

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
