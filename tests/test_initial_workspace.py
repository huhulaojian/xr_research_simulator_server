"""Production reset poses, visible goals and support surfaces must agree."""
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
import pytest

from simulator_server.tasks.base import TASK_RUNNING, TASK_SUCCESS
from simulator_server.tasks.config import load_task_config
from simulator_server.tasks.push_t import PushTTaskAdapter

ASSETS = Path(__file__).resolve().parents[1] / 'assets'


@pytest.mark.parametrize('task', ['pick_place', 'push_t', 'insert_block'])
def test_reset_and_source_geometry_start_at_the_same_lowered_height(task):
    config = load_task_config(ASSETS, task)
    root = ET.parse(ASSETS / 'tasks' / task / 'scene.xml').getroot()
    for item in config['objects']:
        body = root.find("worldbody/body[@name='" + item['body_name'] + "']")
        np.testing.assert_allclose([float(v) for v in body.get('pos').split()], item['initial_pose']['position'], atol=1e-9)
    table = root.find("worldbody/body[@name='table']")
    assert float(table.get('pos').split()[2]) + .04 == pytest.approx(.99)


def test_push_visible_goal_and_both_success_parts_use_the_nearer_receiver():
    config = load_task_config(ASSETS, 'push_t')
    receiver = next(obj for obj in config['objects'] if obj['object_id'] == 'receiver')
    assert receiver['initial_pose']['position'] == pytest.approx([.4, .05, .992])
    assert config['target_pose']['position'] == pytest.approx([.4, .05, 1.005])
    assert config['target_parts']['horizontal']['center'] == pytest.approx([.4, .05, 1.005])
    assert config['target_parts']['vertical']['center'] == pytest.approx([.4, .01, 1.005])
    task = PushTTaskAdapter(config)
    task.start_trial(0)
    for time in [0, .21]:
        task._evaluate_at(time, config['initial_pose']['position'], np.pi / 2, 0)
    assert task.task_state == TASK_RUNNING, 'The nearer goal must still require moving and rotating the starting T.'
    for time in [.3, .51]:
        task._evaluate_at(time, (.55, .05, 1.005), 0, 0)
    assert task.task_state == TASK_RUNNING, 'The old, farther goal must not complete the task.'
    for time in [.6, .81]:
        task._evaluate_at(time, (.4, .05, 1.005), 0, 0)
    assert task.task_state == TASK_SUCCESS


def test_insert_keeps_bimanual_spacing_and_mouth_reference_when_brought_closer():
    config = load_task_config(ASSETS, 'insert_block')
    positions = {o['object_id']: np.array(o['initial_pose']['position']) for o in config['objects']}
    np.testing.assert_allclose(positions['receiver'], [.48, .14, 1.02765725360223])
    np.testing.assert_allclose(positions['insert_block_object'], [.48, -.16, 1.0125])
    np.testing.assert_allclose(positions['insert_block_target'] - positions['receiver'], [0, -.09, 0])
    assert positions['receiver'][1] - positions['insert_block_object'][1] == pytest.approx(.30)


def test_pick_place_operation_object_moves_five_centimetres_right_without_moving_goal():
    config = load_task_config(ASSETS, 'pick_place')
    positions = {obj['object_id']: obj['initial_pose']['position'] for obj in config['objects']}
    np.testing.assert_allclose(positions['pick_place_primary_object'], [.4, -.05, 1.03])
    np.testing.assert_allclose(positions['receiver'], [.4, .1, .99])
