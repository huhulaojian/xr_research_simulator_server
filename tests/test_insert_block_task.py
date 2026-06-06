from simulator_server.tasks.base import TASK_FAILURE, TASK_SUCCESS, TASK_TIMEOUT
from simulator_server.tasks.config import load_task_config
from simulator_server.tasks.insert_block import InsertBlockTaskAdapter


def test_insert_block_config_loads_from_task_asset_directory():
    config = load_task_config(_asset_root(), "insert_block", {})

    assert config["scene_id"] == "insert_block_dm_control"
    assert config["insert_object_body"] == "insert_block_object"
    assert config["objects"][0]["object_id"] == "insert_block_object"


def test_insert_block_success_after_stable_insertion():
    task = InsertBlockTaskAdapter(_task_config())
    task.reset({"trial_id": "trial_a"}, random_seed=1)
    task.start_trial(5.0)

    task._evaluate_at(5.00, (0.07, 0.0, 0.0), (0.0, 0.0, 0.0), 0.0)
    task._evaluate_at(5.31, (0.07, 0.0, 0.0), (0.0, 0.0, 0.0), 0.0)

    state, payload = task.evaluate()
    events = task.drain_events()
    assert state == TASK_SUCCESS
    assert payload["reason"] == "insert_block_success"
    assert payload["insertion_depth_m"] == 0.07
    assert events[0].event_type == "task_success"


def test_insert_block_timeout_emits_timeout_event():
    task = InsertBlockTaskAdapter(_task_config(time_limit_seconds=1.0))
    task.reset({"trial_id": "trial_a"}, random_seed=1)
    task.start_trial(2.0)

    task._evaluate_at(3.0, (0.0, 0.1, 0.0), (0.0, 0.0, 0.0), 0.0)

    state, payload = task.evaluate()
    events = task.drain_events()
    assert state == TASK_TIMEOUT
    assert payload["reason"] == "insert_block_timeout"
    assert events[0].event_type == "task_timeout"


def test_insert_block_out_of_bounds_emits_failure_event():
    task = InsertBlockTaskAdapter(_task_config())
    task.reset({"trial_id": "trial_a"}, random_seed=1)
    task.start_trial(0.0)

    task._evaluate_at(0.1, (1.0, -1.0, 0.0), (0.0, 0.0, 0.0), 0.0)

    state, payload = task.evaluate()
    events = task.drain_events()
    assert state == TASK_FAILURE
    assert payload["reason"] == "insert_block_out_of_bounds"
    assert events[0].event_type == "task_failure"


def _task_config(**overrides):
    config = {
        "insert_object_id": "block",
        "insert_object_body": "block",
        "target_frame_body": "target",
        "insertion_axis": "x",
        "insertion_sign": 1,
        "lateral_axis": "y",
        "vertical_axis": "z",
        "lateral_tolerance_meters": 0.01,
        "vertical_tolerance_meters": 0.01,
        "required_insertion_depth_meters": 0.06,
        "required_stable_seconds": 0.3,
        "velocity_threshold": 0.01,
        "time_limit_seconds": 10.0,
        "failure_zone": {"center": [1.0, -1.0, 0.0], "size": [0.2, 0.2, 0.2]},
    }
    config.update(overrides)
    return config


def _asset_root():
    from pathlib import Path

    return Path(__file__).resolve().parents[1] / "assets"
