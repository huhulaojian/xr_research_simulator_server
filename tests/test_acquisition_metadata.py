"""Simulator reports files, never creates a durable acquisition directory."""

from types import SimpleNamespace

from simulator_server.acquisition_assets import source_manifest
from simulator_server.config import load_config


def test_active_model_and_task_paths_are_reported_with_hashes_without_persistence():
    config = load_config("configs/simulator_server.yaml")
    before = set(config.simulation.asset_root.parent.glob("acquisition_assets"))
    result = source_manifest(
        config,
        SimpleNamespace(robot_type=config.default_robot_type, task_type="pick_place"),
        {"threshold": 0.65},
    )
    assert result["metadata"]["model_file"].endswith(".xml")
    assert result["metadata"]["robot_config_file"].endswith("robot_c02_brainco_arms.yaml")
    assert result["metadata"]["task_directory"] == "assets/tasks/pick_place"
    assert any(item["path"].endswith("/scene.xml") for item in result["files"])
    assert any(item["path"].endswith("/task.yaml") for item in result["files"])
    assert all(len(item["sha256"]) == 64 for item in result["files"])
    assert set(config.simulation.asset_root.parent.glob("acquisition_assets")) == before
    assert not any("mjb" in item["path"] for item in result["files"])
