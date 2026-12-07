"""Moving-socket and opposing-contact regressions using the production task geometry."""
from pathlib import Path
import xml.etree.ElementTree as ET

import mujoco as mj
import numpy as np
import pytest
from dm_control import mujoco

from simulator_server.tasks.base import TASK_FAILURE, TASK_RUNNING, TASK_SUCCESS
from simulator_server.tasks.config import load_task_config
from simulator_server.tasks.insert_block import InsertBlockTaskAdapter
from simulator_server.runtime.dm_control_runtime import DmControlRuntime


@pytest.fixture
def scene():
    assets = Path(__file__).resolve().parents[1] / 'assets'
    config = load_task_config(assets, 'insert_block', {})
    root = ET.parse(assets / 'tasks/insert_block/scene.xml').getroot()
    DmControlRuntime._ensure_ground_plane(root)
    # Kinematic fingertip fixtures provide real, active MuJoCo contact pairs.
    # They exercise task recognition, not robot reachability or grasp stability.
    # Opposing fingertips hold the outside of the sleeve rear and the exposed
    # cylinder tail. Neither fingertip fixture occupies the insertion corridor.
    height = config['objects'][2]['initial_pose']['position'][2]
    forward = config['objects'][2]['initial_pose']['position'][0]
    for side, x, y, width in [('left', forward, .20, .0325), ('right', forward, -.005, .0175)]:
        for digit, sign in [('thumb', -1), ('index', 1)]:
            body = ET.SubElement(root.find('worldbody'), 'body',
                                 name=f'{side}_{digit}_tip_Link', mocap='true',
                                 pos=f'{x + sign * (width + .005)} {y} {height}')
            ET.SubElement(body, 'geom', type='box', size='.006 .012 .015')
    physics = mujoco.Physics.from_xml_string(ET.tostring(root, encoding='unicode'))
    task = InsertBlockTaskAdapter(config)
    task.reset({'trial_id': 'bimanual'}, 1)
    task.start_trial(0)
    move(physics, 'insert_block_object', (forward, .035, height))
    yield task, physics
    physics.free()


def move(physics, name, position, quaternion=None):
    body = physics.model.name2id(name, 'body')
    address = physics.model.jnt_qposadr[physics.model.body_jntadr[body]]
    physics.data.qpos[address:address + 3] = position
    if quaternion is not None:
        physics.data.qpos[address + 3:address + 7] = quaternion
    physics.forward()


def sample(scene, time):
    task, physics = scene
    physics.data.time = time
    physics.forward()
    task.after_step(physics)


def test_free_objects_and_independent_target_publish_the_live_sleeve_mouth(scene):
    task, physics = scene
    model = physics.model
    receiver = model.name2id('receiver', 'body')
    target = model.name2id('insert_block_target', 'body')
    peg = model.name2id('insert_block_object', 'body')
    assert model.body_parentid[target] == 0
    assert model.body_jntnum[target] == 0
    for body in (receiver, peg):
        assert model.jnt_type[model.body_jntadr[body]] == mj.mjtJoint.mjJNT_FREE
    # Left/right placements are relative to the robot's forward (+X) direction.
    assert physics.data.xpos[receiver, 1] > 0 > task.object_configs()[0]['initial_pose']['position'][1]
    quat = np.array([.8, .2, -.3, .4]); quat /= np.linalg.norm(quat)
    move(physics, 'receiver', (.5, .1, 1.4), quat)
    sample(scene, 0)
    rotation = physics.data.xmat[receiver].reshape(3, 3)
    np.testing.assert_allclose(physics.data.xpos[target], (.5, .1, 1.4) + rotation @ [-.09, 0, 0])
    np.testing.assert_allclose(physics.data.xquat[target], quat)
    sample(scene, .31)
    assert task.task_state == TASK_RUNNING


def test_old_world_target_cannot_complete_after_receiver_moves(scene):
    task, physics = scene
    task.task_config['require_bimanual_grasp'] = False
    receiver = physics.model.name2id('receiver', 'body')
    move(physics, 'receiver', physics.data.xpos[receiver] + [0, .1, .1])
    sample(scene, 0)
    sample(scene, .31)
    assert task.task_state == TASK_RUNNING
    assert task.task_payload['stable_seconds'] == 0


@pytest.mark.parametrize('paused', [False, True])
def test_reference_tracks_receiver_without_changing_free_object_state(scene, paused):
    task, physics = scene
    if paused:
        task.set_paused(0, True)
    move(physics, 'receiver', (.5, .12, 1.4), [1, 0, 0, 0])
    positions = physics.data.qpos.copy()
    velocities = physics.data.qvel.copy()
    sample(scene, .1)
    target = physics.model.name2id('insert_block_target', 'body')
    np.testing.assert_allclose(physics.data.xpos[target], [.41, .12, 1.4])
    np.testing.assert_array_equal(physics.data.qpos, positions)
    np.testing.assert_array_equal(physics.data.qvel, velocities)
    assert physics.data.time == .1


def test_runtime_frame_exports_independent_target_using_the_same_judgement_frame():
    import asyncio
    from types import SimpleNamespace
    from simulator_server.main import _build_components

    components = _build_components(SimpleNamespace(config='configs/simulator_server.yaml'))
    asyncio.run(components.engine.load_task('CASBOT_02_7DA', 'insert_block'))
    runtime = components.runtime
    try:
        quat = np.array([.8, .2, -.3, .4]); quat /= np.linalg.norm(quat)
        move(runtime.physics, 'receiver', (.5, .1, 1.4), quat)
        components.engine.active_task.after_step(runtime.physics)
        states = {item.object_id: item.pose for item in runtime._object_poses()}
        receiver = runtime.physics.model.name2id('receiver', 'body')
        rotation = runtime.physics.data.xmat[receiver].reshape(3, 3)
        target_position = runtime.physics.data.xpos[receiver] + rotation @ [-.09, 0, 0]
        np.testing.assert_allclose(states['insert_block_target'].position, target_position)
        np.testing.assert_allclose(states['insert_block_target'].rotation, states['receiver'].rotation)
    finally:
        runtime.physics.free()


def test_real_opposing_contacts_allow_bimanual_success(scene):
    task, _ = scene
    sample(scene, 0)
    sample(scene, .31)
    assert task.task_state == TASK_SUCCESS
    assert task.task_payload['bimanual_held'] is True
    assert task.task_payload['insertion_depth_m'] == pytest.approx(.055)
    assert len(task.drain_events()) == 1


def test_production_geometry_succeeds_without_either_hand_contact(scene):
    task, physics = scene
    physics.data.mocap_pos[:] += 2
    sample(scene, 0)
    sample(scene, .29)
    assert task.task_state == TASK_RUNNING
    sample(scene, .31)
    assert task.task_state == TASK_SUCCESS
    assert not task.task_payload['left_receiver_held']
    assert not task.task_payload['right_object_held']
    assert not task.task_payload['bimanual_grasp_seen']


def test_insertion_is_invariant_to_shared_translation_and_full_3d_rotation(scene):
    task, physics = scene
    quat = np.array([.8, .2, -.3, .4]); quat /= np.linalg.norm(quat)
    flat = np.zeros(9); mj.mju_quat2Mat(flat, quat); rotation = flat.reshape(3, 3)
    origin = np.array(task.object_configs()[2]['initial_pose']['position'])
    shift = np.array([.1, -.05, .4])
    for name in ('receiver', 'insert_block_object'):
        body = physics.model.name2id(name, 'body')
        pos = origin + shift + rotation @ (physics.data.xpos[body] - origin)
        new_quat = np.zeros(4)
        mj.mju_mat2Quat(new_quat, (rotation @ physics.data.xmat[body].reshape(3, 3)).ravel())
        move(physics, name, pos, new_quat)
    physics.data.mocap_pos[:] = origin + shift + (rotation @ (physics.data.mocap_pos - origin).T).T
    physics.data.mocap_quat[:] = quat
    sample(scene, 0)
    sample(scene, .31)
    assert task.task_state == TASK_SUCCESS
    assert task.task_payload['insertion_depth_m'] == pytest.approx(.055)
    assert task.task_payload['lateral_error_m'] < 1e-10
    assert task.task_payload['vertical_error_m'] < 1e-10


@pytest.mark.parametrize('side', ['left', 'right'])
def test_releasing_either_hand_does_not_reset_success_dwell(scene, side):
    task, physics = scene
    sample(scene, 0)
    sample(scene, .2)
    for digit in ('thumb', 'index'):
        body = physics.model.name2id(f'{side}_{digit}_tip_Link', 'body')
        physics.data.mocap_pos[physics.model.body_mocapid[body]] += 2
    sample(scene, .21)
    assert not task.task_payload[f'{side}_' + ('receiver_held' if side == 'left' else 'object_held')]
    assert task.task_payload['stable_seconds'] == pytest.approx(.21)
    assert task.task_state == TASK_RUNNING
    sample(scene, .31)
    assert task.task_state == TASK_SUCCESS


def test_swapped_hands_do_not_prevent_stable_insertion_success(scene):
    task, physics = scene
    left = physics.data.mocap_pos[:2].copy()
    physics.data.mocap_pos[:2] = physics.data.mocap_pos[2:]
    physics.data.mocap_pos[2:] = left
    sample(scene, 0)
    sample(scene, .31)
    assert task.task_state == TASK_SUCCESS
    assert not task.task_payload['bimanual_held']


@pytest.mark.parametrize('invalid', ['beyond_socket', 'crosswise'])
def test_aligned_center_alone_cannot_pass(scene, invalid):
    task, physics = scene
    if invalid == 'beyond_socket':
        move(physics, 'insert_block_object', (.55, .5, 1.078))
    else:
        move(physics, 'insert_block_object', (.55, .1, 1.078), [1, 0, 0, 0])
    sample(scene, 0)
    sample(scene, .31)
    assert task.task_state == TASK_RUNNING
    assert task.task_payload['stable_seconds'] == 0


def test_receiver_drop_is_failure_and_reset_clears_it(scene):
    task, physics = scene
    move(physics, 'receiver', (.4, .6, .5))
    sample(scene, 0)
    sample(scene, .199)
    assert task.task_state == TASK_RUNNING
    sample(scene, .2)
    assert task.task_state == TASK_FAILURE
    event, = task.drain_events()
    assert event.reason == 'insert_block_receiver_dropped'
    assert event.target_object_id == 'receiver'
    task.reset({'trial_id': 'next'}, 2)
    task.start_trial(1)
    move(physics, 'receiver', task.object_configs()[2]['initial_pose']['position'])
    sample(scene, 1)
    sample(scene, 1.31)
    assert task.task_state == TASK_SUCCESS
    assert task.task_payload['receiver_drop_seconds'] == 0


def test_receiver_resting_on_table_is_not_automatically_attached_to_left_hand(scene):
    task, physics = scene
    physics.data.mocap_pos[:] += 2
    config = next(item for item in task.object_configs() if item['object_id'] == 'insert_block_object')
    move(physics, 'insert_block_object', config['initial_pose']['position'])
    for _ in range(200):
        physics.step()
    sample(scene, 1)
    body = physics.model.name2id('receiver', 'body')
    assert physics.data.xpos[body, 2] == pytest.approx(task.object_configs()[2]['initial_pose']['position'][2] - .005, abs=2e-4)
    assert np.isfinite(physics.data.qpos).all()
    assert not physics.data.warning.number.any()
    assert task.task_state == TASK_RUNNING
    assert not task.task_payload['left_receiver_held']


@pytest.mark.parametrize('robot', ['CASBOT_02_7DA', 'CASBOT_W1'])
def test_production_robot_starts_clear_and_reset_restores_both_free_objects(robot):
    import asyncio
    from types import SimpleNamespace
    from simulator_server.main import _build_components

    components = _build_components(SimpleNamespace(config='configs/simulator_server.yaml'))
    asyncio.run(components.engine.load_task(robot, 'insert_block'))
    runtime, task = components.runtime, components.engine.active_task
    physics = runtime.physics
    try:
        for contact in physics.data.contact:
            names = {physics.model.id2name(int(physics.model.geom_bodyid[geom]), 'body')
                     for geom in (contact.geom1, contact.geom2)}
            if names & {'receiver', 'insert_block_object'}:
                assert names <= {'receiver', 'insert_block_object', 'table', 'insert_block_target'}
        # Check the production collision model settles without grasping either object.
        for _ in range(200):
            physics.step()
        for name in ('receiver', 'insert_block_object'):
            assert not task._held_by(physics, name, 'left')
            assert not task._held_by(physics, name, 'right')
            body = physics.model.name2id(name, 'body')
            table_geom = physics.model.name2id('insert_block_table_geom', 'geom')
            table_top = physics.data.geom_xpos[table_geom, 2] + physics.model.geom_size[table_geom, 2]
            assert physics.data.xpos[body, 2] > table_top
        move(physics, 'receiver', (.8, .1, 1.4), [1, 0, 0, 0])
        move(physics, 'insert_block_object', (.7, -.2, 1.3), [1, 0, 0, 0])
        physics.data.qvel[:] = .1
        runtime.reset_trial({'trial_id': 'next'}, 2)
        for obj in task.object_configs():
            body = physics.model.name2id(obj['body_name'], 'body')
            np.testing.assert_allclose(physics.data.xpos[body], obj['initial_pose']['position'])
        np.testing.assert_allclose(physics.data.qvel, 0)
        assert not physics.data.warning.number.any()
    finally:
        physics.free()


def test_left_grip_outside_rear_region_is_observation_only(scene):
    task, physics = scene
    for digit in ('thumb', 'index'):
        body = physics.model.name2id(f'left_{digit}_tip_Link', 'body')
        physics.data.mocap_pos[physics.model.body_mocapid[body], 1] = .08
    sample(scene, 0)
    sample(scene, .31)
    assert task.task_state == TASK_SUCCESS
    assert not task.task_payload['left_receiver_held']
