from __future__ import annotations

from typing import Any

from simulator_server.tasks.base import TaskAdapter
from simulator_server.tasks.empty import EmptyTaskAdapter
from simulator_server.tasks.pick_place import PickPlaceTaskAdapter


def create_task_adapter(task_type: str, task_config: dict[str, Any]) -> TaskAdapter:
    if task_type == "empty":
        return EmptyTaskAdapter(task_config)
    if task_type == "pick_place":
        return PickPlaceTaskAdapter(task_config)
    return TaskAdapter(task_type, task_config)
