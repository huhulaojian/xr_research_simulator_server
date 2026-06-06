from __future__ import annotations

from typing import Any

from simulator_server.tasks.base import TaskAdapter
from simulator_server.tasks.empty import EmptyTaskAdapter
from simulator_server.tasks.insert_block import InsertBlockTaskAdapter
from simulator_server.tasks.pick_place import PickPlaceTaskAdapter
from simulator_server.tasks.push_t import PushTTaskAdapter


def create_task_adapter(task_type: str, task_config: dict[str, Any]) -> TaskAdapter:
    if task_type == "empty":
        return EmptyTaskAdapter(task_config)
    if task_type == "pick_place":
        return PickPlaceTaskAdapter(task_config)
    if task_type == "insert_block":
        return InsertBlockTaskAdapter(task_config)
    if task_type == "push_t":
        return PushTTaskAdapter(task_config)
    return TaskAdapter(task_type, task_config)
