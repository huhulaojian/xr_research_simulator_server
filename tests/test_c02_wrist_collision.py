"""Physical regression for the C02 wrist's internal shell contact at reset takeover."""

import asyncio
import json
from pathlib import Path
from types import SimpleNamespace
import xml.etree.ElementTree as ET

import mujoco
import numpy as np
import pytest

from simulator_server.main import _build_components


HOLD = json.loads((Path(__file__).parent / "fixtures/c02_wrist_reset_hold.json").read_text())


@pytest.mark.parametrize("task_type", ["empty", "pick_place", "push_t", "insert_block"])
def test_c02_wrist_holds_measured_reset_pose_without_internal_collision(task_type):
    components = _build_components(SimpleNamespace(config="configs/simulator_server.yaml"))
    engine = components.engine
    asyncio.run(engine.load_task("CASBOT_02_7DA", task_type))
    physics = engine.runtime.physics
    measured = HOLD["measured"]
    for name, position, velocity in zip(measured["name"], measured["position"], measured["velocity"]):
        physics.named.data.qpos[name] = position
        physics.named.data.qvel[name] = velocity
    physics.forward()
    engine.set_teleoperation_enabled(True)
    command = HOLD["command"]
    targets = dict(zip(command["name"], command["position"]))
    names = engine.command_buffer.control_joint_names
    assert engine.command_buffer.submit(names, [targets[name] for name in names]), engine.command_buffer.snapshot().last_reject_reason
    # Keep the production 0.03 rad / 0.04 rad/s reset gates; require 0.2 s stability.
    for step in range(400):
        engine._step_locked()
        if step >= 360:
            for side in ("left", "right"):
                joint = f"{side}_wrist_pitch_joint"
                assert abs(physics.named.data.qpos[joint] - targets[joint]) < 0.03
                assert abs(physics.named.data.qvel[joint]) < 0.04
    pairs = {
        frozenset(physics.model.id2name(int(physics.model.geom_bodyid[geom]), "body")
                  for geom in (contact.geom1, contact.geom2))
        for contact in physics.data.contact
    }
    for side in ("left", "right"):
        assert frozenset((f"{side}_wrist_yaw_link", f"{side}_wrist_roll_link")) not in pairs


@pytest.mark.parametrize("side", ["left", "right"])
def test_wrist_shell_still_collides_with_external_objects(side):
    components = _build_components(SimpleNamespace(config="configs/simulator_server.yaml"))
    source = components.config.robot_assets["CASBOT_02_7DA"].source
    root = ET.parse(source).getroot()
    root.find("compiler").set("meshdir", str(source.parent / "meshes"))
    model = mujoco.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    wrist_body = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, f"{side}_wrist_yaw_link")
    collision_geom = next(index for index in range(model.ngeom)
                          if model.geom_bodyid[index] == wrist_body and model.geom_contype[index] != 0)
    center = data.geom_xpos[collision_geom].copy()
    center[0] += 0.04
    obstacle_body = ET.SubElement(root.find("worldbody"), "body", name="external_probe_body",
                                 pos=" ".join(map(str, center)))
    ET.SubElement(obstacle_body, "freejoint")
    obstacle = ET.SubElement(obstacle_body, "geom", name="external_probe", type="sphere", size="0.03")
    model = mujoco.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    obstacle_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, obstacle.get("name"))
    assert any(obstacle_id in (contact.geom1, contact.geom2)
               and wrist_body in model.geom_bodyid[[contact.geom1, contact.geom2]]
               for contact in data.contact)
    assert np.isfinite(data.qpos).all()
