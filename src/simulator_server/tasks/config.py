from __future__ import annotations

from pathlib import Path
from typing import Any

import yaml


def load_task_config(asset_root: Path, task_type: str, registry_entry: Any = None) -> dict[str, Any]:
    if isinstance(registry_entry, dict) and registry_entry.get("config_path"):
        config_path = Path(registry_entry["config_path"])
        if not config_path.is_absolute():
            config_path = (asset_root.parent / config_path).resolve()
    else:
        config_path = asset_root / "tasks" / task_type / "task.yaml"

    if not config_path.exists():
        if isinstance(registry_entry, dict):
            task_config = dict(registry_entry)
            task_config.setdefault("task_type", task_type)
            return task_config
        return {}

    with config_path.open("r", encoding="utf-8") as f:
        task_config = yaml.safe_load(f) or {}
    if not isinstance(task_config, dict):
        raise ValueError(f"Task config must be a mapping: {config_path}")
    task_config.setdefault("task_type", task_type)
    task_config.setdefault("config_path", str(config_path))
    return task_config
