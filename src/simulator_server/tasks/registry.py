from __future__ import annotations

from typing import Any

from simulator_server.tasks.base import TaskAdapter
from simulator_server.tasks.empty import EmptyTaskAdapter


def create_task_adapter(task_type: str, task_config: dict[str, Any]) -> TaskAdapter:
    if task_type == "empty":
        return EmptyTaskAdapter(task_config)
    return TaskAdapter(task_type, task_config)
