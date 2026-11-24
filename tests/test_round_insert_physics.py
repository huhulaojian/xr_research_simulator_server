"""Production circular insertion geometry, free motion, and tabletop rolling resistance."""
import asyncio
from types import SimpleNamespace

import mujoco as mj
import numpy as np
import pytest

from simulator_server.main import _build_components


@pytest.fixture
def scene():
    components = _build_components(SimpleNamespace(config='configs/simulator_server.yaml'))
    asyncio.run(components.engine.load_task('CASBOT_02_7DA', 'insert_block'))
    physics = components.runtime.physics
    for _ in range(100): physics.step()
    # Direct physics stepping bypasses Environment.after_step; update the task's
    # independent reference exactly as the production environment does.
    components.engine.active_task.after_step(physics)
    yield components, physics, physics.model.ptr, physics.data.ptr
    physics.free()


def advance(model, data, seconds):
    positions = []
    for _ in range(round(seconds / model.opt.timestep)):
        mj.mj_step(model, data)
        mj.mj_forward(model, data)
        assert np.isfinite(data.qpos).all() and not data.warning.number.any()
        positions.append(data.xpos[model.body('insert_block_object').id].copy())
    return np.asarray(positions)


def rolling_velocity(model, data, speed):
    body = model.body('insert_block_object').id
    address = model.jnt_dofadr[model.body_jntadr[body]]
    radius = model.geom_size[model.geom('insert_block_object_geom').id, 0]
    # Positive X translation with matching spin about the world Y cylinder axis.
    data.qvel[address:address + 3] = [speed, 0, 0]
    data.qvel[address + 3:address + 6] = data.xmat[body].reshape(3, 3).T @ [0, speed / radius, 0]
    mj.mj_forward(model, data)


def test_static_cylinder_does_not_creep_and_contacts_include_rolling_friction(scene):
    _, _, model, data = scene
    initial = data.xpos[model.body('insert_block_object').id].copy()
    trajectory = advance(model, data, 5)
    assert np.max(np.linalg.norm(trajectory[:, :2] - initial[:2], axis=1)) < .0005
    cylinder = model.geom('insert_block_object_geom').id
    table = model.geom('insert_block_table_geom').id
    contacts = [c for c in data.contact if {c.geom1, c.geom2} == {cylinder, table} and c.dist <= 0]
    assert contacts
    assert all(c.dim == 6 for c in contacts)
    assert all(np.allclose(c.friction[3:], [.003, .003]) for c in contacts)
    body = model.body('insert_block_object').id
    dof = model.jnt_dofadr[model.body_jntadr[body]]
    np.testing.assert_array_equal(model.dof_damping[dof:dof + 6], 0)


@pytest.mark.parametrize('speed,limit', [(.02, .002), (.05, .005), (.1, .012)])
def test_gentle_rolling_nudge_stops_near_its_start(scene, speed, limit):
    _, _, model, data = scene
    initial = data.xpos[model.body('insert_block_object').id].copy()
    rolling_velocity(model, data, speed)
    trajectory = advance(model, data, 3)
    assert np.max(np.linalg.norm(trajectory[:, :2] - initial[:2], axis=1)) < limit
    body = model.body('insert_block_object').id
    assert np.linalg.norm(data.cvel[body]) < .002


def test_rolling_friction_has_a_measurable_effect_against_low_resistance_control(scene):
    _, _, model, data = scene
    initial_state = (data.qpos.copy(), data.qvel.copy(), data.ctrl.copy())
    initial = data.xpos[model.body('insert_block_object').id].copy()
    rolling_velocity(model, data, .1)
    stopped = advance(model, data, 1)
    standard_distance = np.max(np.linalg.norm(stopped[:, :2] - initial[:2], axis=1))
    data.qpos[:], data.qvel[:], data.ctrl[:] = initial_state
    data.time = 0
    model.geom_friction[model.geom('insert_block_table_geom').id, 2] = .00001
    mj.mj_forward(model, data)
    rolling_velocity(model, data, .1)
    rolling = advance(model, data, 1)
    control_distance = np.max(np.linalg.norm(rolling[:, :2] - initial[:2], axis=1))
    assert control_distance > .025
    assert standard_distance * 5 < control_distance


def test_cylinder_remains_pushable_and_can_be_lifted_freely(scene):
    _, _, model, data = scene
    body = model.body('insert_block_object').id
    initial = data.xpos[body].copy()
    data.xfrc_applied[body, 0] = .8
    advance(model, data, .2)
    data.xfrc_applied[body, 0] = 0
    assert data.xpos[body, 0] - initial[0] > .005
    data.xfrc_applied[body, 2] = 1
    advance(model, data, .15)
    assert data.xpos[body, 2] - initial[2] > .03


def test_cylinder_tip_and_outside_grip_do_not_hit_sleeve(scene):
    components, physics, model, data = scene
    receiver = model.body('receiver').id
    cylinder = model.body('insert_block_object').id
    target = model.body('insert_block_target').id
    address = model.jnt_qposadr[model.body_jntadr[cylinder]]
    receiver_geoms = set(np.flatnonzero(model.geom_bodyid == receiver))
    cylinder_geom = model.geom('insert_block_object_geom').id
    rotation = data.xmat[target].reshape(3, 3)
    # Sweep from an exposed approach up to the configured maximum tip depth.
    back = model.geom('insert_block_sleeve_back').id
    for tip_depth in np.linspace(-.02, .1795, 80):
        data.qpos[address:address + 3] = data.xpos[target] + rotation @ [tip_depth - .07, 0, 0]
        physics.forward()
        for wall in receiver_geoms:
            clearance = .0004 if wall == back else .004
            assert mj.mj_geomDistance(model, data, cylinder_geom, int(wall), .1, None) > clearance
    assert components.engine.active_task.task_config['maximum_insertion_depth_meters'] == .18
