import asyncio
from types import SimpleNamespace

import numpy as np
import pytest

from simulator_server.tasks.base import TASK_RUNNING, TASK_SUCCESS, TASK_TIMEOUT
from simulator_server.tasks.config import load_task_config
from simulator_server.tasks.geometry import Footprint, overlap_ratio
from simulator_server.tasks.pick_place import PickPlaceTaskAdapter


def test_task_config_loads_from_task_asset_directory():
    config = load_task_config(_asset_root(), "pick_place", {})

    assert config["scene_id"] == "pick_place_dm_control"
    assert config["primary_object_body"] == "pick_place_primary_object"
    assert config["required_overlap_ratio"] == 0.75
    assert config["support_surface_body"] == "table"
    assert config["objects"][0]["object_id"] == "pick_place_primary_object"


def test_overlap_ratio_uses_subject_area():
    subject = Footprint(center=(0.0, 0.0), size=(2.0, 2.0))
    target = Footprint(center=(0.5, 0.0), size=(1.0, 2.0))

    assert overlap_ratio(subject, target) == 0.5


def test_pick_place_success_after_stable_overlap():
    task = PickPlaceTaskAdapter(_task_config())
    task.reset({"trial_id": "trial_a"}, random_seed=1)
    task.start_trial(10.0)

    task._evaluate_at(10.00, (0.0, 0.0, 0.0), object_linear_speed=0.0, table_contact=True)
    task._evaluate_at(10.31, (0.0, 0.0, 0.0), object_linear_speed=0.0, table_contact=True)

    state, payload = task.evaluate()
    events = task.drain_events()
    assert state == TASK_SUCCESS
    assert payload["reason"] == "pick_place_success"
    assert events[0].event_type == "task_success"


def test_pick_place_timeout_emits_timeout_event():
    task = PickPlaceTaskAdapter(_task_config(time_limit_seconds=1.0))
    task.reset({"trial_id": "trial_a"}, random_seed=1)
    task.start_trial(2.0)

    task._evaluate_at(3.0, (0.5, 0.5, 0.0), object_linear_speed=0.0, table_contact=False)

    state, payload = task.evaluate()
    events = task.drain_events()
    assert state == TASK_TIMEOUT
    assert payload["reason"] == "pick_place_timeout"
    assert events[0].event_type == "task_timeout"


@pytest.mark.parametrize("required_stable", [0.0, 0.25])
def test_stationary_projection_without_table_contact_never_succeeds(required_stable):
    task = PickPlaceTaskAdapter(_task_config(required_stable_seconds=required_stable))
    task.start_trial(0.0)
    for time in (0.0, 0.5, 1.0):
        task._evaluate_at(time, (0.0, 0.0, 1.0), 0.0, table_contact=False)
    assert task.task_state == TASK_RUNNING
    assert task.task_payload["overlap_ratio"] == 1.0
    assert task.task_payload["table_contact"] is False
    assert task.task_payload["stable_seconds"] == 0.0
    assert not task.drain_events()


@pytest.mark.parametrize("offset, expected", [
    (0.25, TASK_SUCCESS), (0.2501, TASK_RUNNING), (0.35, TASK_RUNNING),
])
def test_75_percent_coverage_boundary_with_table_contact(offset, expected):
    task = PickPlaceTaskAdapter(_task_config())
    task.start_trial(0.0)
    for time in (0.0, 0.31):
        task._evaluate_at(time, (-offset, 0.0, 0.0), 0.0, table_contact=True)
    assert task.task_state == expected


def test_losing_table_contact_restarts_stable_timer():
    task = PickPlaceTaskAdapter(_task_config(required_stable_seconds=0.25))
    task.start_trial(0.0)
    task._evaluate_at(0.0, (0.0, 0.0, 0.0), 0.0, table_contact=True)
    task._evaluate_at(0.2, (0.0, 0.0, 0.0), 0.0, table_contact=False)
    task._evaluate_at(0.3, (0.0, 0.0, 0.0), 0.0, table_contact=True)
    task._evaluate_at(0.5, (0.0, 0.0, 0.0), 0.0, table_contact=True)
    assert task.task_state == TASK_RUNNING
    task._evaluate_at(0.56, (0.0, 0.0, 0.0), 0.0, table_contact=True)
    assert task.task_state == TASK_SUCCESS


@pytest.mark.parametrize("first, second, distance, constraint, expected", [
    (0, 1, -0.0001, 0, True),
    (1, 0, 0.0, 0, True),
    (0, 1, 0.0001, 0, False),  # Nearby but separated.
    (0, 1, -0.0001, -1, False),  # No active constraint.
    (0, 2, -0.0001, 0, False),  # Hand contact alone is insufficient.
    (0, 3, -0.0001, 0, False),  # Ground contact is not table contact.
    (2, 1, -0.0001, 0, False),  # The hand touching the table is insufficient.
])
def test_contact_detection_uses_actual_object_table_pair(
    first, second, distance, constraint, expected,
):
    task = PickPlaceTaskAdapter(_task_config())
    contacts = [SimpleNamespace(
        geom1=first, geom2=second, dist=distance, efc_address=constraint,
    )]
    # Additional hand contact must not disqualify an object supported by the table.
    contacts.append(SimpleNamespace(geom1=0, geom2=2, dist=-0.0001, efc_address=1))
    physics = SimpleNamespace(
        model=SimpleNamespace(
            geom_bodyid=np.array([1, 2, 3, 4]),
            name2id=lambda name, kind: {"cube": 1, "table": 2}[name],
        ),
        data=SimpleNamespace(contact=contacts, ncon=len(contacts)),
    )
    assert task._has_table_contact(physics) is expected


@pytest.mark.parametrize("robot", ["CASBOT_02_7DA", "CASBOT_W1"])
def test_physics_hover_above_goal_fails_then_landing_succeeds(robot):
    from simulator_server.main import _build_components

    components = _build_components(SimpleNamespace(config="configs/simulator_server.yaml"))
    engine = components.engine
    asyncio.run(engine.load_task(robot, "pick_place"))
    asyncio.run(engine.start_trial("placement"))
    physics, task = engine.runtime.physics, engine.active_task
    freejoint = "pick_place_primary_object_freejoint"
    goal = task.task_config["goal_zone"]["center"]
    physics.named.data.qpos[freejoint] = [goal[0], goal[1], 1.2, 1, 0, 0, 0]
    physics.named.data.qvel[freejoint] = np.zeros(6)
    for time in (0.0, 0.5):
        physics.data.time = time
        physics.forward()
        task.after_step(physics)
    assert task.task_state == TASK_RUNNING
    assert task.task_payload["overlap_ratio"] == pytest.approx(1.0)
    assert task.task_payload["table_contact"] is False

    physics.named.data.qpos[freejoint] = [goal[0], goal[1], 1.06, 1, 0, 0, 0]
    physics.forward()
    for _ in range(120):
        engine._step_locked()
    assert task.task_state == TASK_SUCCESS
    assert task.task_payload["table_contact"] is True
    assert task.task_payload["stable_seconds"] >= 0.25
    assert task.task_payload["object_linear_speed"] <= 0.02


def _task_config(**overrides):
    config = {
        "primary_object_id": "cube",
        "primary_object_body": "cube",
        "primary_object_size": [1.0, 1.0, 1.0],
        "table_plane_axes": ["x", "y"],
        "required_overlap_ratio": 0.75,
        "required_stable_seconds": 0.3,
        "velocity_threshold": 0.01,
        "time_limit_seconds": 10.0,
        "goal_zone": {"center": [0.0, 0.0, 0.0], "size": [1.0, 1.0, 0.1]},
    }
    config.update(overrides)
    return config


def _asset_root():
    from pathlib import Path

    return Path(__file__).resolve().parents[1] / "assets"
