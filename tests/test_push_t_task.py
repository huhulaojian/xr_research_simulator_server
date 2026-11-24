import math

import pytest

from simulator_server.tasks.base import TASK_RUNNING, TASK_SUCCESS, TASK_TIMEOUT
from simulator_server.tasks.config import load_task_config
from simulator_server.tasks.push_t import PushTTaskAdapter


def test_push_t_config_loads_from_task_asset_directory():
    config = load_task_config(_asset_root(), "push_t", {})

    assert config["scene_id"] == "push_t_dm_control"
    assert config["push_object_body"] == "push_t_object"
    assert config["objects"][0]["object_id"] == "push_t_object"
    assert config["required_part_overlap_ratio"] == 0.65
    assert config["required_stable_seconds"] == 0.2
    assert config["time_limit_seconds"] == 120.0
    assert "position_tolerance_meters" not in config
    assert "yaw_tolerance_degrees" not in config
    assert "velocity_threshold" not in config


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


def test_push_t_yaw_error_is_recorded_but_does_not_gate_sufficient_overlap():
    task = PushTTaskAdapter(_task_config())
    task.reset({"trial_id": "trial_a"}, random_seed=1)
    task.start_trial(5.0)

    task._evaluate_at(5.00, (0.0, 0.0, 0.0), 0.2, 0.0)
    task._evaluate_at(5.30, (0.0, 0.0, 0.0), 0.2, 0.0)

    state, payload = task.evaluate()
    assert state == TASK_SUCCESS
    assert payload["yaw_error_deg"] > 5.0
    assert payload["horizontal_overlap_ratio"] >= 0.65
    assert payload["vertical_overlap_ratio"] >= 0.65


def test_push_t_speed_is_recorded_but_does_not_gate_success():
    task = PushTTaskAdapter(_task_config())
    task.start_trial(0.0)
    task._evaluate_at(0.0, (0.0, 0.0, 0.0), 0.0, 0.05)
    task._evaluate_at(0.21, (0.005, 0.0, 0.0), 0.0, 0.05)
    assert task.task_state == TASK_SUCCESS
    assert task.task_payload["object_linear_speed"] == 0.05


@pytest.mark.parametrize("yaw_degrees, expected", [
    (-5.0, TASK_SUCCESS), (5.0, TASK_SUCCESS),
    (-5.1, TASK_SUCCESS), (5.1, TASK_SUCCESS),
    (-90.0, TASK_RUNNING), (90.0, TASK_RUNNING),
    (-180.0, TASK_RUNNING), (180.0, TASK_RUNNING),
    (-360.0, TASK_SUCCESS), (360.0, TASK_SUCCESS),
])
def test_push_t_rotated_overlap_accepts_both_directions(yaw_degrees, expected):
    task = PushTTaskAdapter(_task_config())
    task.start_trial(0.0)
    for time in (0.0, 0.21):
        task._evaluate_at(time, (0.0, 0.0, 0.0), math.radians(yaw_degrees), 0.0)
    assert task.task_state == expected


@pytest.mark.parametrize("target_yaw, object_yaw", [(179.0, -179.0), (-179.0, 179.0)])
def test_push_t_yaw_error_uses_shortest_angle_across_wrap_boundary(target_yaw, object_yaw):
    task = PushTTaskAdapter(_task_config(target_pose={
        "position": [0.0, 0.0, 0.0], "yaw_degrees": target_yaw,
    }))
    task.start_trial(0.0)
    task._evaluate_at(0.0, (0.0, 0.0, 0.0), math.radians(object_yaw), 0.0)
    assert task.task_payload["yaw_error_deg"] == pytest.approx(2.0)


@pytest.mark.parametrize("offset, expected", [
    (-0.014, TASK_SUCCESS), (0.014, TASK_SUCCESS),
    (-0.014001, TASK_RUNNING), (0.014001, TASK_RUNNING),
])
def test_production_65_percent_boundary_without_position_gate(offset, expected):
    config = load_task_config(_asset_root(), "push_t", {})
    task = PushTTaskAdapter(config)
    task.start_trial(0.0)
    target = config["target_pose"]["position"]
    position = (target[0] + offset, target[1], target[2])
    for time in (0.0, 0.21):
        task._evaluate_at(time, position, 0.0, 0.05)
    assert task.task_state == expected
    assert task.task_payload["position_error_m"] > 0.01
    if expected == TASK_SUCCESS:
        assert task.task_payload["vertical_overlap_ratio"] == pytest.approx(0.65)


def test_parts_must_pass_individually_not_on_average():
    config = load_task_config(_asset_root(), "push_t", {})
    task = PushTTaskAdapter(config)
    task.start_trial(0.0)
    target = config["target_pose"]["position"]
    for time in (0.0, 0.21):
        task._evaluate_at(time, (target[0] + 0.016, target[1], target[2]), 0.0, 0.0)
    payload = task.task_payload
    assert payload["horizontal_overlap_ratio"] > 0.65
    assert payload["vertical_overlap_ratio"] < 0.65
    assert (payload["horizontal_overlap_ratio"] + payload["vertical_overlap_ratio"]) / 2 > 0.65
    assert task.task_state == TASK_RUNNING


def test_insufficient_overlap_restarts_the_continuous_dwell():
    task = PushTTaskAdapter(_task_config())
    task.start_trial(0.0)
    task._evaluate_at(0.0, (0.0, 0.0, 0.0), 0.0, 0.0)
    task._evaluate_at(0.15, (0.5, 0.5, 0.0), 0.0, 0.0)
    assert task.task_payload["stable_seconds"] == 0.0
    task._evaluate_at(0.2, (0.0, 0.0, 0.0), 0.0, 0.0)
    task._evaluate_at(0.35, (0.0, 0.0, 0.0), 0.0, 0.0)
    assert task.task_state == TASK_RUNNING
    task._evaluate_at(0.41, (0.0, 0.0, 0.0), 0.0, 0.0)
    assert task.task_state == TASK_SUCCESS


def test_rotated_long_bar_does_not_keep_full_overlap():
    config = load_task_config(_asset_root(), "push_t", {})
    task = PushTTaskAdapter(config)
    overlap = task._part_overlap("horizontal", config["target_pose"]["position"], math.pi / 2)
    assert overlap == pytest.approx(1 / 3)


def test_zero_dwell_still_requires_sufficient_overlap():
    task = PushTTaskAdapter(_task_config(required_stable_seconds=0.0))
    task.start_trial(0.0)
    task._evaluate_at(0.0, (0.5, 0.5, 0.0), 0.0, 0.0)
    assert task.task_state == TASK_RUNNING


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


def _task_config(**overrides):
    config = {
        "push_object_id": "push_t",
        "push_object_body": "push_t",
        "push_object_freejoint": "push_t_freejoint",
        "table_plane_axes": ["x", "y"],
        "target_pose": {"position": [0.0, 0.0, 0.0], "yaw_degrees": 0.0},
        "initial_pose": {"position": [0.0, 0.0, 0.0]},
        "required_part_overlap_ratio": 0.65,
        "required_stable_seconds": 0.2,
        "time_limit_seconds": 10.0,
        "parts": {
            "horizontal": {"local_center": [0.0, 0.0, 0.0], "size": [1.0, 0.2, 0.1]},
            "vertical": {"local_center": [0.0, -0.3, 0.0], "size": [0.2, 0.6, 0.1]},
        },
        "target_parts": {
            "horizontal": {"center": [0.0, 0.0, 0.0], "size": [1.0, 0.2, 0.1]},
            "vertical": {"center": [0.0, -0.3, 0.0], "size": [0.2, 0.6, 0.1]},
        },
    }
    config.update(overrides)
    return config


def _asset_root():
    from pathlib import Path

    return Path(__file__).resolve().parents[1] / "assets"
