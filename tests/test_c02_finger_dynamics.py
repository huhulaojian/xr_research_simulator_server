"""Physical response of all 22 BrainCo finger actuators at the production timestep."""

from pathlib import Path
import xml.etree.ElementTree as ET

import mujoco
import numpy as np
import pytest

from simulator_server.control.finger_motion import FingerMotionConfig, FingerTargetLimiter


SOURCE = (
    Path(__file__).resolve().parents[1]
    / "assets/robots/CASBOT02_7dof_with_Brainco/CASBOT02_ENCOS_7dof_shell_20251015.xml"
)
FINGERS = ("thumb", "index", "middle", "ring", "pinky")


@pytest.fixture(scope="module")
def model():
    root = ET.parse(SOURCE).getroot()
    root.find("compiler").set("meshdir", str(SOURCE.parent / "meshes"))
    model = mujoco.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))
    model.opt.timestep = 0.005
    return model


def finger_actuators(model):
    ids = np.array([
        i for i in range(model.nu)
        if any(f"_{finger}_" in model.actuator(i).name for finger in FINGERS)
    ])
    assert len(ids) == 22
    return ids


def rest_state(model):
    data = mujoco.MjData(model)
    for side in ("left", "right"):
        data.qpos[model.joint(f"{side}_elbow_pitch_joint").qposadr] = -1.57
    data.ctrl[:] = data.qpos[model.jnt_qposadr[model.actuator_trnid[:, 0]]]
    mujoco.mj_forward(model, data)
    return data


@pytest.mark.parametrize("contacts_enabled, amplitude", [(False, 0.5), (False, 1.0), (True, 0.5)])
def test_force_limited_fingers_close_within_one_second_and_release_within_350ms(model, contacts_enabled, amplitude):
    # A simultaneous 1 rad fist brings different fingers into genuine contact;
    # use 0.5 rad to verify unobstructed tracking with collision checking enabled.
    flags = model.opt.disableflags
    if not contacts_enabled:
        model.opt.disableflags |= mujoco.mjtDisableBit.mjDSBL_CONTACT
    try:
        data = rest_state(model)
        actuators = finger_actuators(model)
        qpos = model.jnt_qposadr[model.actuator_trnid[actuators, 0]]
        groups = [[i for i in actuators if model.actuator(i).name.startswith(side)] for side in ("left", "right")]
        limiter = FingerTargetLimiter(FingerMotionConfig(3, 6), groups, data.ctrl)
        for target in (amplitude, 0.0):
            requested = data.ctrl.copy()
            requested[actuators] = target
            trace = []
            for _ in range(200):
                data.ctrl[:] = limiter.apply(requested, model.opt.timestep)
                mujoco.mj_step(model, data)
                trace.append(data.qpos[qpos].copy())
                assert np.all(data.actuator_force[actuators] <= model.actuator_forcerange[actuators, 1] + 1e-9)
                assert np.all(data.actuator_force[actuators] >= model.actuator_forcerange[actuators, 0] - 1e-9)
            trace = np.asarray(trace)
            # Reduced closing torque intentionally trades fist speed for gentle
            # contact. Release has a separate, faster physical torque budget.
            deadline = 189 if target else 69
            assert np.max(np.abs(trace[deadline:] - target)) < 0.05 * amplitude
            overshoot = np.max(trace - target) if target else np.max(-trace)
            # 0.02 rad is about 1 mm at a 5 cm finger lever. This bounds the
            # reduced-damping profile, including physical zero-limit compliance.
            assert overshoot < 0.02
            assert not data.warning.number.any()
    finally:
        model.opt.disableflags = flags


def test_fingertip_inertia_matches_submillimeter_marker_geometry(model):
    tips = [i for i in range(model.nbody) if "_tip" in model.body(i).name]
    assert len(tips) == 10
    for tip in tips:
        # Preserve imported mass; the mesh marker fits inside a 1 mm radius.
        assert model.body_mass[tip] == pytest.approx(6.54498e-5)
        assert np.linalg.norm(model.body_ipos[tip]) < 0.001
        assert np.all(model.body_inertia[tip] > 0)
        assert np.max(model.body_inertia[tip]) < model.body_mass[tip] * 0.001**2


def test_repeated_open_close_is_bounded_with_contacts_enabled(model):
    data = rest_state(model)
    actuators = finger_actuators(model)
    qpos = model.jnt_qposadr[model.actuator_trnid[actuators, 0]]
    for target in (0.5, 1.0, 0.0) * 3:
        data.ctrl[actuators] = target
        for _ in range(100):
            mujoco.mj_step(model, data)
            assert np.isfinite(data.qpos).all()
            assert np.isfinite(data.qvel).all()
            assert np.max(np.abs(data.actuator_force[actuators])) <= 0.6 + 1e-9
            assert not data.warning.number.any()
        if target == 0.0:
            assert np.max(np.abs(data.qpos[qpos])) < 0.001


def test_finger_impedance_profile_bounds_the_actual_compiled_motors_and_keeps_wrists(model):
    for actuator in finger_actuators(model):
        name = model.actuator(actuator).name
        assert model.actuator_gainprm[actuator, 0] == 10
        assert model.actuator_forcelimited[actuator]
        assert model.actuator_forcerange[actuator] == pytest.approx([-.6, .6 if "thumb" in name else .15])
        joint = model.actuator_trnid[actuator, 0]
        assert model.dof_damping[model.jnt_dofadr[joint]] == .12
    for side in ("left", "right"):
        for axis in ("yaw", "pitch", "roll"):
            assert model.actuator(f"{side}_wrist_{axis}_joint_position").gainprm[0] == 300


def test_finger_contact_material_uses_finite_patch_friction_without_new_attachment(model):
    for geom in range(model.ngeom):
        if not model.geom_contype[geom]:
            continue
        body = model.body(model.geom_bodyid[geom]).name
        if any(f"_{finger}_" in body for finger in FINGERS):
            assert model.geom_condim[geom] == 6
            assert model.geom_friction[geom] == pytest.approx([1.2, .004, .0002])
            assert model.geom_solref[geom] == pytest.approx([.02, 1])
    assert model.neq == 0


def test_adjacent_hand_links_remain_contact_free_across_finger_ranges(model):
    data = rest_state(model)
    forbidden = {
        frozenset((model.body(f"{side}_wrist_roll_link").id,
                   model.body(f"{side}_thumb_proximal_{suffix}").id))
        for side, suffix in (("left", "Link"), ("right", "link"))
    }
    joints = model.actuator_trnid[finger_actuators(model), 0]
    qpos = model.jnt_qposadr[joints]
    for fraction in np.linspace(0.0, 1.0, 11):
        data.qpos[qpos] = (
            model.jnt_range[joints, 0]
            + fraction * np.diff(model.jnt_range[joints], axis=1).ravel()
        )
        mujoco.mj_forward(model, data)
        for contact in data.contact:
            bodies = model.geom_bodyid[[contact.geom1, contact.geom2]]
            assert frozenset(bodies) not in forbidden
            # Check direct adjacency including fixed fingertip marker bodies.
            first, second = model.body_weldid[bodies]
            if first and second:
                assert first != model.body_weldid[model.body_parentid[second]]
                assert second != model.body_weldid[model.body_parentid[first]]


@pytest.mark.parametrize("side, suffix", [("left", "Link"), ("right", "link")])
@pytest.mark.parametrize("part", ["palm", "thumb"])
@pytest.mark.parametrize("shape", ["box", "plane"])
def test_palm_and_thumb_keep_external_contacts(model, side, suffix, part, shape):
    data = rest_state(model)
    mesh_name = f"{side}_base_link" if part == "palm" else f"{side}_thumb_proximal_{suffix}"
    mesh_id = model.mesh(mesh_name).id
    geom = next(i for i in range(model.ngeom)
                if model.geom_type[i] == mujoco.mjtGeom.mjGEOM_MESH
                and model.geom_dataid[i] == mesh_id and model.geom_contype[i] != 0)
    root = ET.parse(SOURCE).getroot()
    root.find("compiler").set("meshdir", str(SOURCE.parent / "meshes"))
    vertices = model.mesh_vert[
        model.mesh_vertadr[mesh_id]:model.mesh_vertadr[mesh_id] + model.mesh_vertnum[mesh_id]
    ]
    world_vertices = vertices @ data.geom_xmat[geom].reshape(3, 3).T + data.geom_xpos[geom]
    # Shallow surface contact, avoiding fully contained convex test shapes.
    if shape == "box":
        position = world_vertices[np.argmax(world_vertices[:, 0])].copy()
        position[0] += 0.019  # 2 cm half-width leaves 1 mm penetration.
    else:
        position = np.array([0.0, 0.0, np.min(world_vertices[:, 2]) + 0.001])
    ET.SubElement(root.find("worldbody"), "geom", name="external_probe", type=shape,
                  pos=" ".join(map(str, position)),
                  size="0.02 0.02 0.02" if shape == "box" else "3 3 0.01")
    probe_model = mujoco.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))
    probe_data = rest_state(probe_model)
    probe = probe_model.geom("external_probe").id
    target = next(i for i in range(probe_model.ngeom)
                  if probe_model.geom_type[i] == mujoco.mjtGeom.mjGEOM_MESH
                  and probe_model.geom_dataid[i] == probe_model.mesh(mesh_name).id
                  and probe_model.geom_contype[i] != 0)
    assert any({contact.geom1, contact.geom2} == {probe, target}
               for contact in probe_data.contact)
