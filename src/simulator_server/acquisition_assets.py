"""Identify loaded task asset files; never persist acquisition data on Simulator."""

import hashlib
import json
from dataclasses import asdict
from pathlib import Path


def source_manifest(config, scene, effective_task):
    project_root = Path(config.simulation.asset_root).resolve().parent
    robot = config.robot_assets[scene.robot_type]
    task_directory = Path(config.simulation.asset_root) / "tasks" / scene.task_type
    paths = {Path(robot.source), Path(robot.robot_config)}
    paths.update(
        path
        for path in Path(robot.source).parent.rglob("*")
        if path.is_file() and not path.name.startswith(".")
    )
    paths.update(
        path
        for path in task_directory.rglob("*")
        if path.is_file() and not path.name.startswith(".")
    )
    files = []
    for path in sorted(paths):
        resolved = path.resolve()
        if not resolved.is_relative_to(project_root):
            raise ValueError("Asset is outside the configured simulator project: " + str(path))
        files.append(
            {
                "path": str(resolved.relative_to(project_root)),
                "sha256": hashlib.sha256(resolved.read_bytes()).hexdigest(),
                "size": resolved.stat().st_size,
            }
        )
    return {
        "schema_version": "research_simulation_asset_sources_v1",
        "source_root": str(project_root),
        "metadata": {
            "role": "simulation",
            "robot_type": scene.robot_type,
            "task_type": scene.task_type,
            "model_file": str(Path(robot.source).resolve().relative_to(project_root)),
            "robot_config_file": str(Path(robot.robot_config).resolve().relative_to(project_root)),
            "task_directory": str(task_directory.resolve().relative_to(project_root)),
            "effective_task_config": json.loads(json.dumps(dict(effective_task), default=str)),
            "effective_app_config": json.loads(json.dumps(asdict(config), default=str)),
        },
        "files": files,
    }
