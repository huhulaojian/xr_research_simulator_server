from __future__ import annotations

from typing import Any

from simulator_server.tasks.base import TASK_RUNNING, TaskAdapter


class EmptyTaskAdapter(TaskAdapter):
    def __init__(self, task_config: dict[str, Any]):
        super().__init__("empty", task_config)

    def evaluate(self):
        if self.task_state != TASK_RUNNING:
            return self.task_state, dict(self.task_payload)
        payload = dict(self.task_payload)
        payload["robot_only"] = True
        return self.task_state, payload
