"""Drop failures through the real task adapters and production scene geometry."""
from pathlib import Path
from types import SimpleNamespace
import xml.etree.ElementTree as ET

import numpy as np
import pytest
from dm_control import mujoco

from simulator_server.tasks.base import TASK_FAILURE, TASK_RUNNING, TASK_TIMEOUT
from simulator_server.tasks.config import load_task_config
from simulator_server.tasks.registry import create_task_adapter
from simulator_server.runtime.dm_control_runtime import DmControlRuntime


@pytest.fixture(params=['pick_place', 'push_t', 'insert_block'])
def scene(request):
    name = request.param
    assets = Path(__file__).resolve().parents[1] / 'assets'
    config = load_task_config(assets, name, {})
    assert 'failure_zone' not in config
    task = create_task_adapter(name, config)
    root = ET.parse(assets / 'tasks' / name / 'scene.xml').getroot()
    DmControlRuntime._ensure_ground_plane(root)
    physics = mujoco.Physics.from_xml_string(ET.tostring(root, encoding='unicode'))
    task.reset({'trial_id': 'drop'}, 0)
    task.start_trial(0.0)
    yield name, task, physics
    physics.free()


def sample(scene, time, position, quaternion=(1, 0, 0, 0)):
    _, task, physics = scene
    # Insert Block now has two independent free bodies; move only the peg.
    body_name = task.task_config.get('insert_object_body',
                 task.task_config.get('primary_object_body', 'push_t_object'))
    body = physics.model.name2id(body_name, 'body')
    address = physics.model.jnt_qposadr[physics.model.body_jntadr[body]]
    physics.data.qpos[address:address + 7] = [*position, *quaternion]
    physics.data.qvel[:] = 0
    physics.data.time = time
    physics.forward()
    task.after_step(physics)


@pytest.mark.parametrize('height', [1.5, None])
def test_former_failure_strip_allows_holding_and_tabletop_motion(scene, height):
    name, task, _ = scene
    position = {'pick_place': (.35, -.23, 1.05), 'push_t': (.55, -.26, 1.035),
                'insert_block': (.38, -.24, 1.04)}[name]
    if height is not None:
        position = (*position[:2], height)
    for time in [0, .3, 1]:
        sample(scene, time, position)
    assert task.task_state == TASK_RUNNING
    assert not task.task_payload['drop_below_threshold']
    assert not task.task_payload['object_ground_contact']


@pytest.mark.parametrize('xy', [(.4, .6), (.4, -.6), (-.2, 0), (1.2, 0)])
def test_drop_on_every_side_requires_dwell_and_emits_once(scene, xy):
    name, task, _ = scene
    position = (*xy, .5)
    sample(scene, 0, position)
    sample(scene, .199, position)
    assert task.task_state == TASK_RUNNING
    sample(scene, .2, position)
    assert task.task_state == TASK_FAILURE
    assert task.task_payload['reason'] == name + '_object_dropped'
    assert task.task_payload['drop_seconds'] == pytest.approx(.2)
    events = task.drain_events()
    assert len(events) == 1 and events[0].event_type == 'task_failure'
    sample(scene, 500, position)
    assert task.task_state == TASK_FAILURE
    assert not task.drain_events()


def test_threshold_uses_whole_object_and_excludes_exact_boundary(scene):
    _, task, _ = scene
    sample(scene, 0, (.4, .6, .9))
    top = task.task_payload['object_top_height_m']
    z = .9 + task.task_payload['drop_height_threshold_m'] - top
    for time in [.1, .4]:
        sample(scene, time, (.4, .6, z))
    assert task.task_state == TASK_RUNNING
    assert not task.task_payload['drop_below_threshold']
    sample(scene, .5, (.4, .6, z - .001))
    sample(scene, .7, (.4, .6, z - .001))
    assert task.task_state == TASK_FAILURE


def test_recovery_restarts_drop_dwell(scene):
    _, task, _ = scene
    for time in [0, .15]:
        sample(scene, time, (.4, .6, .5))
    sample(scene, .16, (.4, .6, 1.2))
    assert task.task_payload['drop_seconds'] == 0
    for time in [.2, .39]:
        sample(scene, time, (.4, .6, .5))
    assert task.task_state == TASK_RUNNING
    sample(scene, .4, (.4, .6, .5))
    assert task.task_state == TASK_FAILURE


def test_pause_excluded_and_reset_clears_drop_dwell(scene):
    _, task, _ = scene
    sample(scene, 0, (.4, .6, .5))
    sample(scene, .1, (.4, .6, .5))
    task.set_paused(.1, True)
    sample(scene, 10, (.4, .6, .5))
    assert task.task_payload['drop_seconds'] == pytest.approx(.1)
    task.set_paused(10.1, False)
    sample(scene, 10.19, (.4, .6, .5))
    assert task.task_state == TASK_RUNNING
    sample(scene, 10.2, (.4, .6, .5))
    assert task.task_state == TASK_FAILURE
    task.reset({'trial_id': 'next'}, 1)
    task.start_trial(20)
    sample(scene, 20, (.4, .6, .5))
    assert task.task_state == TASK_RUNNING
    assert task.task_payload['drop_seconds'] == 0


def test_timeout_still_precedes_confirmed_drop(scene):
    name, task, _ = scene
    task.task_config['time_limit_seconds'] = .2
    sample(scene, 0, (.4, .6, .5))
    sample(scene, .2, (.4, .6, .5))
    assert task.task_state == TASK_TIMEOUT
    assert task.task_payload['reason'] == name + '_timeout'


def test_actual_free_fall_outside_table_is_detected(scene):
    _, task, physics = scene
    sample(scene, 0, (.4, .6, 1.1))
    for _ in range(600):
        physics.step()
        task.after_step(physics)
        if task.task_state != TASK_RUNNING:
            break
    assert task.task_state == TASK_FAILURE
    assert task.task_payload['drop_seconds'] >= .2 - 1e-12


def test_drop_pending_cannot_become_success_by_projection(scene):
    name, task, _ = scene
    task.task_config['drop_failure']['required_seconds'] = .5
    goal = {'pick_place': (.4, .1), 'push_t': (.55, .05), 'insert_block': (.59, 0)}[name]
    for time in [0, .31]:
        sample(scene, time, (*goal, .9))
    assert task.task_state == TASK_RUNNING
    assert task.task_payload['stable_seconds'] == 0
    sample(scene, .5, (*goal, .9))
    assert task.task_state == TASK_FAILURE


def test_rotated_geometry_controls_height_including_both_t_parts(scene):
    name, task, _ = scene
    # Compare both T roll directions; pitching the peg makes its long axis vertical.
    q = (np.sqrt(.5), np.sqrt(.5), 0, 0) if name == 'push_t' else (np.sqrt(.5), 0, np.sqrt(.5), 0)
    z = .92 if name == 'push_t' else .94
    for time in [0, .3]:
        sample(scene, time, (.4, .6, z), q)
    expected_top = {'pick_place': .97, 'push_t': .94, 'insert_block': 1.01}[name]
    # Positive roll puts the stem downward: the crossbar is the highest part.
    assert task.task_payload['object_top_height_m'] == pytest.approx(expected_top)
    if name == 'push_t':
        task.reset({'trial_id': 'stem-up'}, 0)
        task.start_trial(0)
        q = (np.sqrt(.5), -np.sqrt(.5), 0, 0)
        for time in [0, .3]:
            sample(scene, time, (.4, .6, z), q)
        assert task.task_payload['object_top_height_m'] == pytest.approx(1.0)
    assert task.task_state == TASK_RUNNING


@pytest.mark.parametrize('clearance', [.05, 2.0])
def test_ground_contact_fails_immediately_without_height_dwell(scene, clearance):
    name, task, _ = scene
    task.task_config['drop_failure']['clearance_meters'] = clearance
    half_height = {'pick_place': .03, 'push_t': .015, 'insert_block': .0175}[name]
    sample(scene, 0, (.4, .6, half_height - .0001))
    assert task.task_state == TASK_FAILURE
    assert task.task_payload['object_ground_contact'] is True
    assert task.task_payload['drop_seconds'] == 0
    if clearance == 2.0:
        assert not task.task_payload['drop_below_threshold']
    assert task.task_payload['reason'] == name + '_object_dropped'
    assert len(task.drain_events()) == 1
    sample(scene, .01, (.4, .6, half_height - .0001))
    assert not task.drain_events()


def test_pause_defers_ground_failure_until_resume(scene):
    name, task, _ = scene
    task.set_paused(0, True)
    half_height = {'pick_place': .03, 'push_t': .015, 'insert_block': .0175}[name]
    position = (.4, .6, half_height - .0001)
    sample(scene, 20, position)
    assert task.task_state == TASK_RUNNING
    task.set_paused(20, False)
    sample(scene, 20, position)
    assert task.task_state == TASK_FAILURE


def test_timeout_takes_priority_over_ground_contact(scene):
    name, task, _ = scene
    half_height = {'pick_place': .03, 'push_t': .015, 'insert_block': .0175}[name]
    sample(scene, task.task_config['time_limit_seconds'], (.4, .6, half_height - .0001))
    assert task.task_state == TASK_TIMEOUT
    assert task.task_payload['object_ground_contact'] is True


def test_nearby_ground_margin_contact_is_not_failure(scene):
    name, task, _ = scene
    # Compile the margin so MuJoCo's broad-phase bounds include it as well.
    path = Path(__file__).resolve().parents[1] / 'assets' / 'tasks' / name / 'scene.xml'
    root = ET.parse(path).getroot()
    DmControlRuntime._ensure_ground_plane(root)
    root.find(".//geom[@name='ground']").set('margin', '.01')
    half_height = {'pick_place': .03, 'push_t': .015, 'insert_block': .0175}[name]
    physics = mujoco.Physics.from_xml_string(ET.tostring(root, encoding='unicode'))
    try:
        ground = physics.model.name2id('ground', 'geom')
        sample((name, task, physics), 0, (.4, .6, half_height + .005))
        contacts = physics.data.contact[:physics.data.ncon]
        assert any(c.dist > 0 and ground in (c.geom1, c.geom2) for c in contacts)
    finally:
        physics.free()
    assert task.task_state == TASK_RUNNING
    assert not task.task_payload['object_ground_contact']


def test_ground_contact_only_accepts_active_object_ground_pairs(scene):
    _, task, physics = scene
    config = task.task_config['drop_failure']
    ground = physics.model.name2id('ground', 'geom')
    table = physics.model.name2id(config['table_geom'], 'geom')
    def detected(first, second, dist=0, address=0):
        contact = SimpleNamespace(geom1=first, geom2=second, dist=dist, efc_address=address)
        fake = SimpleNamespace(model=physics.model, data=SimpleNamespace(ncon=1, contact=[contact]))
        return task._drop_detector.ground_contact(fake)
    for name in config['object_geoms']:
        obj = physics.model.name2id(name, 'geom')
        assert detected(ground, obj) and detected(obj, ground)
        assert not detected(ground, obj, dist=.001)
        assert not detected(ground, obj, address=-1)
        assert not detected(table, obj)
    assert not detected(ground, table)
