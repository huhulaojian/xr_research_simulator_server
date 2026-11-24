"""Load/release regressions using the composed production scenes and timestep."""

import asyncio
from itertools import product
from types import SimpleNamespace
import xml.etree.ElementTree as ET

import mujoco
import numpy as np
import pytest

from simulator_server.main import _build_components


OBJECTS = {
    "pick_place": "pick_place_primary_object",
    "push_t": "push_t_object",
    "insert_block": "insert_block_object",
}


@pytest.fixture(params=list(product(("CASBOT_02_7DA", "CASBOT_W1"), OBJECTS)))
def scene(request):
    robot, task = request.param
    components = _build_components(SimpleNamespace(config="configs/simulator_server.yaml"))
    asyncio.run(components.engine.load_task(robot, task))
    physics = components.runtime.physics
    model, data = physics.model.ptr, physics.data.ptr
    _advance(model, data, 0.5)
    return SimpleNamespace(
        runtime=components.runtime, task=task, model=model, data=data,
        body=model.body(OBJECTS[task]).id, table=model.geom(f"{task}_table_geom").id,
    )


def _advance(model, data, seconds):
    for _ in range(round(seconds / model.opt.timestep)):
        mujoco.mj_step(model, data)
    mujoco.mj_forward(model, data)
    _check_state(data)


def _check_state(data):
    assert np.isfinite(data.qpos).all()
    assert np.isfinite(data.qvel).all()
    assert not data.warning.number.any()


def _vertical_bounds(model, data, body):
    geoms = np.flatnonzero(model.geom_bodyid == body)
    centers = data.geom_xpos[geoms, 2]
    radii = []
    for geom in geoms:
        rotation = data.geom_xmat[geom].reshape(3, 3)
        if model.geom_type[geom] == mujoco.mjtGeom.mjGEOM_CYLINDER:
            axis = abs(rotation[2, 2])
            radius, half_length = model.geom_size[geom, :2]
            radii.append(half_length * axis + radius * np.sqrt(max(0, 1 - axis**2)))
        else:
            radii.append(np.abs(rotation[2]) @ model.geom_size[geom])
    radii = np.asarray(radii)
    return np.min(centers - radii), np.max(centers + radii)


def _sample(model, data, body, table, seconds):
    top = data.geom_xpos[table, 2] + model.geom_size[table, 2]
    samples = []
    for _ in range(round(seconds / model.opt.timestep)):
        mujoco.mj_step(model, data)
        mujoco.mj_forward(model, data)
        _check_state(data)
        bottom, _ = _vertical_bounds(model, data, body)
        samples.append((top - bottom, data.xipos[body, 2], data.cvel[body, 5]))
    return np.asarray(samples)


@pytest.mark.parametrize("load_newtons", [20.0, 100.0, 200.0])
def test_table_resists_sustained_load_without_launching_on_release(scene, load_newtons):
    m, d, body, table = scene.model, scene.data, scene.body, scene.table
    resting_height = d.xipos[body, 2]
    d.xfrc_applied[body, 2] = -load_newtons
    pressed = _sample(m, d, body, table, 1.0)
    assert pressed[:, 0].max() < 0.0002  # Less than 0.2 mm even at 200 N.
    d.xfrc_applied[body, 2] = 0.0
    released = _sample(m, d, body, table, 1.0)
    assert released[:, 1].max() - resting_height < 0.0002
    assert released[:, 2].max() < 0.01
    assert abs(released[-1, 1] - resting_height) < 0.0001


def test_position_driven_press_releases_without_table_rebound(scene):
    original, original_data = scene.model, scene.data
    _, object_top = _vertical_bounds(original, original_data, scene.body)
    path = scene.runtime._compose_scene_mjcf(scene.runtime.task.task_config)
    root = ET.parse(path).getroot()
    center = original_data.xipos[scene.body]
    pad = ET.SubElement(root.find("worldbody"), "body", name="test_press_pad",
                        pos=f"{center[0]} {center[1]} {object_top + 0.02}")
    ET.SubElement(pad, "joint", name="test_press_joint", type="slide", axis="0 0 1",
                  limited="false", damping="200", armature="0")
    ET.SubElement(pad, "geom", name="test_press_geom", type="box",
                  size="0.02 0.02 0.01", mass="1")
    ET.SubElement(root.find("actuator"), "position", name="test_press_actuator",
                  joint="test_press_joint", kp="10000", forcelimited="true",
                  forcerange="-200 200")
    m = mujoco.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))
    m.opt.timestep = original.opt.timestep
    d = mujoco.MjData(m)
    d.qpos[:original.nq] = original_data.qpos
    d.ctrl[:original.nu] = original_data.ctrl
    mujoco.mj_forward(m, d)
    body = m.body(OBJECTS[scene.task]).id
    table = m.geom(f"{scene.task}_table_geom").id
    actuator = m.actuator("test_press_actuator").id
    pad_geom = m.geom("test_press_geom").id
    resting_height = d.xipos[body, 2]

    # Drive through the object's top, hold the compression, then retract.
    d.ctrl[actuator] = -0.04
    pressed = _sample(m, d, body, table, 2.0)
    assert pressed[:, 0].max() < 0.0005
    contact_force = 0.0
    for index, contact in enumerate(d.contact):
        pair = (contact.geom1, contact.geom2)
        if pad_geom in pair and body in m.geom_bodyid[list(pair)]:
            force = np.zeros(6)
            mujoco.mj_contactForce(m, d, index, force)
            contact_force += force[0]
    assert contact_force > 50.0  # Exercise loaded contact, not an empty press.

    d.ctrl[actuator] = 0.06
    released = _sample(m, d, body, table, 1.0)
    assert released[:, 1].max() - resting_height < 0.0005
    assert released[:, 2].max() < 0.01
    assert abs(released[-1, 1] - resting_height) < 0.0001


@pytest.mark.parametrize("drop_height", [0.01, 0.05])
def test_placing_object_on_table_does_not_bounce(scene, drop_height):
    m, d, body, table = scene.model, scene.data, scene.body, scene.table
    address = m.jnt_qposadr[m.body_jntadr[body]]
    d.qpos[address + 2] += drop_height
    d.qvel[:] = 0.0
    mujoco.mj_forward(m, d)
    trajectory = _sample(m, d, body, table, 1.0)
    contact = np.flatnonzero(trajectory[:, 0] >= 0.0)
    assert len(contact) > 0
    after_impact = trajectory[contact[0]:, 0]
    # Impact penetration has a separate allowance from sustained loading.
    assert after_impact.max() < 0.002
    assert after_impact.min() > -0.0005
