import pytest

from simulator_server.tasks.base import TASK_RUNNING, TASK_SUCCESS, TASK_TIMEOUT
from simulator_server.tasks.config import load_task_config
from simulator_server.tasks.insert_block import InsertBlockTaskAdapter


def test_insert_block_config_loads_from_task_asset_directory():
    config = load_task_config(_asset_root(), "insert_block", {})

    assert config["scene_id"] == "insert_block_dm_control"
    assert config["insert_object_body"] == "insert_block_object"
    assert config["objects"][0]["object_id"] == "insert_block_object"
    assert config["required_insertion_depth_meters"] == 0.05
    assert config["maximum_insertion_depth_meters"] == 0.18
    assert config["fit_contact_tolerance_meters"] == 0.0005
    assert config["require_bimanual_grasp"] is False
    assert config["require_grasp_during_hold"] is False
    assert config["success_rule_version"] == "round_insert_v3"
    assert config["insertion_depth_reference"] == "tip"
    assert "velocity_threshold" not in config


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


@pytest.mark.parametrize("tip_depth, expected", [
    (.0499, TASK_RUNNING), (.05, TASK_SUCCESS), (.06, TASK_SUCCESS),
    (.065, TASK_SUCCESS), (.0651, TASK_SUCCESS), (.14, TASK_SUCCESS),
    (.18, TASK_SUCCESS), (.1805, TASK_SUCCESS), (.1806, TASK_RUNNING),
])
def test_tip_depth_uses_the_real_cavity_and_allows_deeper_insertion(tip_depth, expected):
    task = InsertBlockTaskAdapter(load_task_config(_asset_root(), "insert_block", {}))
    task.start_trial(0)
    for time in (0., .31):
        task._evaluate_at(time, (tip_depth - .07, 0, 1.2), (0, 0, 1.2), .05,
                          left_receiver_held=True, right_object_held=True)
    assert task.task_state == expected
    assert task.task_payload["insertion_depth_m"] == pytest.approx(tip_depth)
    assert task.task_payload["center_depth_m"] == pytest.approx(tip_depth - .07)
    assert task.task_payload["object_linear_speed"] == .05


@pytest.mark.parametrize("lateral,vertical,expected", [
    (.0055, 0., TASK_SUCCESS), (.0056, 0., TASK_RUNNING),
    (0., .0055, TASK_SUCCESS), (0., .0056, TASK_RUNNING),
    (.003, .003, TASK_SUCCESS), (.004, .004, TASK_RUNNING),
])
def test_round_alignment_uses_radial_error(lateral, vertical, expected):
    task = InsertBlockTaskAdapter(load_task_config(_asset_root(), "insert_block", {}))
    task.start_trial(0)
    for time in (0., .31):
        task._evaluate_at(time, (-.015, lateral, 1.2 + vertical), (0, 0, 1.2), 0,
                          left_receiver_held=True, right_object_held=True)
    assert task.task_state == expected


def test_tilt_and_offset_together_must_fit_the_actual_bore():
    from scipy.spatial.transform import Rotation
    task = InsertBlockTaskAdapter(load_task_config(_asset_root(), "insert_block", {}))
    task.start_trial(0)
    tilt = Rotation.from_euler('z', 3, degrees=True).as_matrix()
    for time in (0., .31):
        task._evaluate_at(time, (-.015, .003, 1.2), (0, 0, 1.2), 0,
                          object_rotation=tilt, left_receiver_held=True, right_object_held=True)
    assert task.task_state == TASK_RUNNING
    assert task.task_payload['radial_error_m'] == pytest.approx(.003)
    assert not task.task_payload['bore_fit']
    assert task.task_payload['bore_axis_error_m'] > .005


def test_fully_inserted_cylinder_checks_its_finite_inside_section():
    from scipy.spatial.transform import Rotation
    task = InsertBlockTaskAdapter(load_task_config(_asset_root(), "insert_block", {}))
    task.start_trial(0)
    tilt = Rotation.from_euler('z', 3, degrees=True).as_matrix()
    for time in (0., .31):
        task._evaluate_at(time, (.11, 0, 1.2), (0, 0, 1.2), 0,
                          object_rotation=tilt, left_receiver_held=True, right_object_held=True)
    assert task.task_state == TASK_SUCCESS
    assert task.task_payload['bore_fit']
    assert task.task_payload['bore_axis_error_m'] < .004


def test_small_tilt_that_physically_fits_is_not_rejected_by_an_extra_angle_gate():
    import math
    from scipy.spatial.transform import Rotation
    task = InsertBlockTaskAdapter(load_task_config(_asset_root(), "insert_block", {}))
    task.start_trial(0)
    angle = math.radians(6)
    center = .055 - .07 * math.cos(angle)
    lateral = -math.tan(angle) * (.0275 - center)
    for time in (0., .31):
        task._evaluate_at(time, (center, lateral, 1.2), (0, 0, 1.2), 0,
                          object_rotation=Rotation.from_euler('z', 6, degrees=True).as_matrix(),
                          left_receiver_held=True, right_object_held=True)
    assert task.task_state == TASK_SUCCESS
    assert task.task_payload['axis_error_degrees'] == pytest.approx(6)
    assert task.task_payload['bore_fit']


def test_seated_insertion_succeeds_without_grasp_history_after_reset():
    task = InsertBlockTaskAdapter(load_task_config(_asset_root(), "insert_block", {}))
    task.start_trial(0)
    task._evaluate_at(0, (-.12, 0, 1.2), (0, 0, 1.2), 0,
                      left_receiver_held=True, right_object_held=True)
    for time in (.1, .41):
        task._evaluate_at(time, (.109, 0, 1.205), (0, 0, 1.2), 0)
    assert task.task_state == TASK_SUCCESS
    assert task.task_payload['bimanual_grasp_seen']
    assert not task.task_payload['bimanual_held']
    task.reset({'trial_id': 'next'}, 2)
    task.start_trial(1)
    for time in (1., 1.31):
        task._evaluate_at(time, (.109, 0, 1.205), (0, 0, 1.2), 0)
    assert task.task_state == TASK_SUCCESS
    assert not task.task_payload['bimanual_grasp_seen']


def test_insertion_without_any_grasp_requires_continuous_stable_geometry():
    task = InsertBlockTaskAdapter(load_task_config(_asset_root(), "insert_block", {}))
    task.start_trial(0)
    task._evaluate_at(0, (-.015, 0, 1.2), (0, 0, 1.2), 0)
    task._evaluate_at(.29, (-.015, 0, 1.2), (0, 0, 1.2), 0)
    assert task.task_state == TASK_RUNNING
    # Moving outside the bore must reset the dwell even with sufficient depth.
    task._evaluate_at(.30, (-.015, .006, 1.2), (0, 0, 1.2), 0)
    assert task.task_payload['stable_seconds'] == 0
    task._evaluate_at(.40, (-.015, 0, 1.2), (0, 0, 1.2), 0)
    task._evaluate_at(.69, (-.015, 0, 1.2), (0, 0, 1.2), 0)
    assert task.task_state == TASK_RUNNING
    task._evaluate_at(.71, (-.015, 0, 1.2), (0, 0, 1.2), 0)
    assert task.task_state == TASK_SUCCESS
    assert not task.task_payload['bimanual_grasp_seen']
    assert not task.task_payload['grasp_satisfied']
    assert task.task_payload['reason'] == 'insert_block_success'


def _task_config(**overrides):
    config = {
        "insert_object_id": "block",
        "insert_object_body": "block",
        "target_frame_body": "target",
        "insertion_axis": "x",
        "insertion_sign": 1,
        "lateral_axis": "y",
        "vertical_axis": "z",
        "lateral_tolerance_meters": 0.015,
        "vertical_tolerance_meters": 0.02,
        "required_insertion_depth_meters": 0.03,
        "required_stable_seconds": 0.3,
        "time_limit_seconds": 10.0,
    }
    config.update(overrides)
    return config


def _asset_root():
    from pathlib import Path

    return Path(__file__).resolve().parents[1] / "assets"
