from simulator_server.tasks.base import TASK_FAILURE, TASK_RUNNING, TASK_SUCCESS, TASK_TIMEOUT
from simulator_server.tasks.config import load_task_config
from simulator_server.tasks.push_t import PushTTaskAdapter


def test_push_t_config_loads_from_task_asset_directory():
    config = load_task_config(_asset_root(), "push_t", {})

    assert config["scene_id"] == "push_t_dm_control"
    assert config["push_object_body"] == "push_t_object"
    assert config["objects"][0]["object_id"] == "push_t_object"


def test_push_t_success_after_stable_target_alignment():
    task = PushTTaskAdapter(_task_config())
    task.reset({"trial_id": "trial_a"}, random_seed=1)
    task.start_trial(5.0)

    task._evaluate_at(5.00, (0.0, 0.0, 0.0), 0.0, 0.0)
    task._evaluate_at(5.21, (0.0, 0.0, 0.0), 0.0, 0.0)

    state, payload = task.evaluate()
    events = task.drain_events()
    assert state == TASK_SUCCESS
    assert payload["reason"] == "push_t_success"
    assert payload["horizontal_overlap_ratio"] == 1.0
    assert payload["vertical_overlap_ratio"] == 1.0
    assert events[0].event_type == "task_success"


def test_push_t_yaw_error_prevents_success():
    task = PushTTaskAdapter(_task_config())
    task.reset({"trial_id": "trial_a"}, random_seed=1)
    task.start_trial(5.0)

    task._evaluate_at(5.00, (0.0, 0.0, 0.0), 0.2, 0.0)
    task._evaluate_at(5.30, (0.0, 0.0, 0.0), 0.2, 0.0)

    state, payload = task.evaluate()
    assert state == TASK_RUNNING
    assert payload["yaw_error_deg"] > 5.0
    assert task.drain_events() == []


def test_push_t_timeout_emits_timeout_event():
    task = PushTTaskAdapter(_task_config(time_limit_seconds=1.0))
    task.reset({"trial_id": "trial_a"}, random_seed=1)
    task.start_trial(2.0)

    task._evaluate_at(3.0, (0.5, 0.5, 0.0), 0.0, 0.0)

    state, payload = task.evaluate()
    events = task.drain_events()
    assert state == TASK_TIMEOUT
    assert payload["reason"] == "push_t_timeout"
    assert events[0].event_type == "task_timeout"


def test_push_t_out_of_bounds_emits_failure_event():
    task = PushTTaskAdapter(_task_config())
    task.reset({"trial_id": "trial_a"}, random_seed=1)
    task.start_trial(0.0)

    task._evaluate_at(0.1, (1.0, -1.0, 0.0), 0.0, 0.0)

    state, payload = task.evaluate()
    events = task.drain_events()
    assert state == TASK_FAILURE
    assert payload["reason"] == "push_t_out_of_bounds"
    assert events[0].event_type == "task_failure"


def _task_config(**overrides):
    config = {
        "push_object_id": "push_t",
        "push_object_body": "push_t",
        "push_object_freejoint": "push_t_freejoint",
        "table_plane_axes": ["x", "y"],
        "target_pose": {"position": [0.0, 0.0, 0.0], "yaw_degrees": 0.0},
        "initial_pose": {"position": [0.0, 0.0, 0.0]},
        "position_tolerance_meters": 0.01,
        "yaw_tolerance_degrees": 5.0,
        "required_part_overlap_ratio": 0.75,
        "required_stable_seconds": 0.2,
        "velocity_threshold": 0.01,
        "time_limit_seconds": 10.0,
        "parts": {
            "horizontal": {"local_center": [0.0, 0.0, 0.0], "size": [1.0, 0.2, 0.1]},
            "vertical": {"local_center": [0.0, -0.3, 0.0], "size": [0.2, 0.6, 0.1]},
        },
        "target_parts": {
            "horizontal": {"center": [0.0, 0.0, 0.0], "size": [1.0, 0.2, 0.1]},
            "vertical": {"center": [0.0, -0.3, 0.0], "size": [0.2, 0.6, 0.1]},
        },
        "failure_zone": {"center": [1.0, -1.0, 0.0], "size": [0.2, 0.2, 0.2]},
    }
    config.update(overrides)
    return config


def _asset_root():
    from pathlib import Path

    return Path(__file__).resolve().parents[1] / "assets"
