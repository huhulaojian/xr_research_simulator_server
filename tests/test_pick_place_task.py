from simulator_server.tasks.base import TASK_FAILURE, TASK_SUCCESS, TASK_TIMEOUT
from simulator_server.tasks.config import load_task_config
from simulator_server.tasks.geometry import Footprint, overlap_ratio
from simulator_server.tasks.pick_place import PickPlaceTaskAdapter


def test_task_config_loads_from_task_asset_directory():
    config = load_task_config(_asset_root(), "pick_place", {})

    assert config["scene_id"] == "pick_place_dm_control"
    assert config["primary_object_body"] == "pick_place_primary_object"
    assert config["objects"][0]["object_id"] == "pick_place_primary_object"


def test_overlap_ratio_uses_subject_area():
    subject = Footprint(center=(0.0, 0.0), size=(2.0, 2.0))
    target = Footprint(center=(0.5, 0.0), size=(1.0, 2.0))

    assert overlap_ratio(subject, target) == 0.5


def test_pick_place_success_after_stable_overlap():
    task = PickPlaceTaskAdapter(_task_config())
    task.reset({"trial_id": "trial_a"}, random_seed=1)
    task.start_trial(10.0)

    task._evaluate_at(10.00, (0.0, 0.0, 0.0), object_linear_speed=0.0)
    task._evaluate_at(10.31, (0.0, 0.0, 0.0), object_linear_speed=0.0)

    state, payload = task.evaluate()
    events = task.drain_events()
    assert state == TASK_SUCCESS
    assert payload["reason"] == "pick_place_success"
    assert events[0].event_type == "task_success"


def test_pick_place_timeout_emits_timeout_event():
    task = PickPlaceTaskAdapter(_task_config(time_limit_seconds=1.0))
    task.reset({"trial_id": "trial_a"}, random_seed=1)
    task.start_trial(2.0)

    task._evaluate_at(3.0, (0.5, 0.5, 0.0), object_linear_speed=0.0)

    state, payload = task.evaluate()
    events = task.drain_events()
    assert state == TASK_TIMEOUT
    assert payload["reason"] == "pick_place_timeout"
    assert events[0].event_type == "task_timeout"


def test_pick_place_failure_zone_emits_failure_event():
    task = PickPlaceTaskAdapter(_task_config())
    task.reset({"trial_id": "trial_a"}, random_seed=1)
    task.start_trial(0.0)

    task._evaluate_at(0.1, (1.0, 0.0, 0.0), object_linear_speed=0.0)

    state, payload = task.evaluate()
    events = task.drain_events()
    assert state == TASK_FAILURE
    assert payload["reason"] == "pick_place_drop_to_table"
    assert events[0].event_type == "task_failure"


def _task_config(**overrides):
    config = {
        "primary_object_id": "cube",
        "primary_object_body": "cube",
        "primary_object_size": [1.0, 1.0, 1.0],
        "table_plane_axes": ["x", "y"],
        "required_overlap_ratio": 0.7,
        "required_stable_seconds": 0.3,
        "velocity_threshold": 0.01,
        "time_limit_seconds": 10.0,
        "goal_zone": {"center": [0.0, 0.0, 0.0], "size": [1.0, 1.0, 0.1]},
        "failure_zone": {"center": [1.0, 0.0, 0.0], "size": [1.0, 1.0, 0.1]},
    }
    config.update(overrides)
    return config


def _asset_root():
    from pathlib import Path

    return Path(__file__).resolve().parents[1] / "assets"
