from pathlib import Path
from types import SimpleNamespace
import asyncio
import xml.etree.ElementTree as ET

import pytest

from simulator_server.tasks.base import TASK_RUNNING, TASK_SUCCESS, TASK_TIMEOUT
from simulator_server.tasks.config import load_task_config
from simulator_server.tasks.registry import create_task_adapter


def task_and_evaluate(name, *, at_goal=False):
    config = load_task_config(Path(__file__).resolve().parents[1] / 'assets', name, {})
    config['time_limit_seconds'] = 2.0
    task = create_task_adapter(name, config)
    task.reset({'trial_id': 'trial'}, 0)
    task.start_trial(10.0)
    if name == 'pick_place':
        position = config['goal_zone']['center'] if at_goal else (0.4, 0, 1.06)
        evaluate = lambda time: task._evaluate_at(time, position, 0.0, table_contact=True)
    elif name == 'push_t':
        position = config['target_pose']['position'] if at_goal else (0.35, -0.08, 1.035)
        evaluate = lambda time: task._evaluate_at(time, position, 0.0, 0.0)
    else:
        target = (0.56, 0, 1.16)
        position = (0.54, 0, 1.16) if at_goal else (0.38, 0, 1.045)
        evaluate = lambda time: task._evaluate_at(time, position, target, 0.0, left_receiver_held=True, right_object_held=True)
    return task, evaluate


@pytest.mark.parametrize('name', ['pick_place', 'push_t', 'insert_block'])
def test_pause_excludes_time_and_does_not_timeout(name):
    task, evaluate = task_and_evaluate(name)
    evaluate(10.1)
    task.set_paused(10.1, True)
    task.set_paused(50.0, True)  # Duplicate request must not move the pause boundary.
    evaluate(110.1)
    assert task.task_state == TASK_RUNNING
    assert task.task_payload['elapsed_seconds'] == pytest.approx(.1)
    task.set_paused(110.1, False)
    task.set_paused(111.0, False)
    evaluate(111.9)
    assert task.task_state == TASK_RUNNING
    assert task.task_payload['elapsed_seconds'] == pytest.approx(1.9)
    evaluate(112.1)
    assert task.task_state == TASK_TIMEOUT


@pytest.mark.parametrize('name', ['pick_place', 'push_t', 'insert_block'])
def test_pause_does_not_count_toward_stable_success(name):
    task, evaluate = task_and_evaluate(name, at_goal=True)
    evaluate(10.0)
    task.set_paused(10.05, True)
    evaluate(50.0)
    assert task.task_state == TASK_RUNNING
    task.set_paused(50.05, False)
    evaluate(50.1)
    assert task.task_state == TASK_RUNNING
    evaluate(50.5)
    assert task.task_state == TASK_SUCCESS
    task.reset({'trial_id': 'next'}, 0)
    assert not task.is_paused
    assert task.trial_time(3.0) == 3.0


def test_pause_rejects_stale_trial_without_changing_current_clock():
    from simulator_server.main import _build_components

    task, evaluate = task_and_evaluate('pick_place')
    evaluate(10.1)
    engine = _build_components(SimpleNamespace(config='configs/simulator_server.yaml')).engine
    asyncio.run(engine.load_task('CASBOT_02_7DA', 'pick_place'))
    engine.active_trial_id = 'trial'
    engine.active_task = task
    engine.latest_frame = SimpleNamespace(sim_time=10.1)
    try:
        with pytest.raises(ValueError, match='matching active trial'):
            asyncio.run(engine.set_trial_paused('old', True))
        assert not task.is_paused
        assert asyncio.run(engine.set_trial_paused('trial', True)) == 10.1
        assert task.is_paused
    finally:
        engine.runtime.physics.free()


def test_pick_place_visible_receiver_is_the_success_target():
    task, evaluate = task_and_evaluate('pick_place', at_goal=True)
    receiver = next(item for item in task.object_configs() if item['object_id'] == 'receiver')
    assert task.task_config['goal_zone']['center'] == receiver['initial_pose']['position']
    scene = ET.parse(Path(__file__).resolve().parents[1] / 'assets/tasks/pick_place/scene.xml')
    body = scene.find(".//body[@name='receiver']")
    assert list(map(float, body.attrib['pos'].split())) == receiver['initial_pose']['position']
    size = list(map(float, body.find('geom').attrib['size'].split()))
    assert [2 * value for value in size] == task.task_config['goal_zone']['size']
    evaluate(10.0)
    evaluate(10.3)
    assert task.task_state == TASK_SUCCESS
