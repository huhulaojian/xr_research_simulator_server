"""Check an explicit real BrainCo left-hand pickup fixture, without object attachment.

The wrist follows a prescribed path; fingers, contacts, gravity and the receiver
are physical. This is a component experiment, not full-arm or headset validation.
A failed candidate does not prove that every human-controlled grasp must fail.
"""
import argparse
import copy
import hashlib
import json
from pathlib import Path
import xml.etree.ElementTree as ET

import mujoco
import numpy as np

from simulator_server.control.finger_motion import FingerMotionConfig, FingerTargetLimiter

REPOSITORY = Path(__file__).resolve().parents[1]
MODEL_SOURCE = REPOSITORY / 'assets/robots/CASBOT02_7dof_with_Brainco/CASBOT02_ENCOS_7dof_shell_20251015.xml'
TASK_SOURCE = REPOSITORY / 'assets/tasks/insert_block/scene.xml'


def build_fixture():
    root = ET.parse(MODEL_SOURCE).getroot()
    root.find('compiler').set('meshdir', str(MODEL_SOURCE.parent / 'meshes'))
    world = root.find('worldbody')
    hand = copy.deepcopy(world.find(".//body[@name='left_wrist_roll_link']"))
    hand.remove(hand.find('joint'))
    hand.set('mocap', 'true')
    world.clear()
    world.append(hand)
    hand_bodies = {body.get('name') for body in hand.iter('body')}
    hand_joints = {joint.get('name') for joint in hand.iter('joint')}
    for actuator in list(root.find('actuator')):
        if actuator.get('joint') not in hand_joints:
            root.find('actuator').remove(actuator)
    # Retain production palm/thumb exclusions; dropping them changes hand behavior.
    for exclusion in list(root.find('contact')):
        if exclusion.get('body1') not in hand_bodies or exclusion.get('body2') not in hand_bodies:
            root.find('contact').remove(exclusion)
    scene = ET.parse(TASK_SOURCE).getroot()
    receiver = copy.deepcopy(scene.find(".//body[@name='receiver']"))
    receiver.set('pos', '0 0 ' + receiver.get('pos').split()[2])
    receiver.set('quat', '1 0 0 0')
    world.append(receiver)
    table = copy.deepcopy(scene.find(".//body[@name='table']"))
    table.set('pos', '0 0 ' + table.get('pos').split()[2])
    world.append(table)
    used = {geom.get('mesh') for geom in world.iter('geom') if geom.get('mesh')}
    for mesh in list(root.find('asset').findall('mesh')):
        if mesh.get('name') not in used:
            root.find('asset').remove(mesh)
    root.find('option').set('timestep', '.005')
    return mujoco.MjModel.from_xml_string(ET.tostring(root, encoding='unicode'))


def run_case(model, weight):
    data = mujoco.MjData(model)
    receiver = model.body('receiver').id
    receiver_geoms = set(np.flatnonzero(model.geom_bodyid == receiver))
    hand_geoms = {geom for geom in range(model.ngeom) if model.geom_contype[geom]
                  and model.body(int(model.geom_bodyid[geom])).name.startswith('left_')}
    joints = [model.joint(index) for index in range(model.njnt)
              if model.joint(index).name.startswith('left_')]
    controls = [model.actuator(joint.name + '_position').id for joint in joints]
    opened = np.array([1.5184] + [0.] * 10)
    closed = np.array([1.5184, .35, .35] + [1.46, 1.69] * 4)
    for joint, value in zip(joints, opened):
        data.qpos[joint.qposadr] = value
    angle = .67426865
    rotation = np.array([[1, 0, 0], [0, np.cos(angle), -np.sin(angle)],
                         [0, np.sin(angle), np.cos(angle)]])
    mujoco.mj_forward(model, data)
    initial = data.xpos[receiver].copy()
    wrist = initial - rotation @ [-.05, -.05939357, -.15681442]
    data.mocap_pos[0] = wrist
    data.mocap_quat[0] = [np.cos(angle / 2), np.sin(angle / 2), 0, 0]
    data.ctrl[controls] = opened
    mujoco.mj_forward(model, data)
    penetration = max([0.] + [-float(contact.dist) for contact in data.contact
        if (contact.geom1 in receiver_geoms and contact.geom2 in hand_geoms)
        or (contact.geom2 in receiver_geoms and contact.geom1 in hand_geoms)])
    targets = data.ctrl.copy()
    targets[controls] = opened + (closed - opened) * weight
    limiter = FingerTargetLimiter(FingerMotionConfig(3, 6), [controls], data.ctrl)
    samples = []
    for tick in range(1200):
        time = tick * .005
        lift = np.clip(time - 1.5, 0, 1)
        lift = lift * lift * (3 - 2 * lift)
        data.mocap_pos[0] = wrist + [0, 0, .08 * lift]
        data.ctrl[:] = limiter.apply(targets, .005)
        mujoco.mj_step(model, data)
        mujoco.mj_forward(model, data)
        touching = []
        for contact in data.contact:
            if contact.dist > 0 or contact.efc_address < 0:
                continue
            if contact.geom1 in receiver_geoms:
                other = contact.geom2
            elif contact.geom2 in receiver_geoms:
                other = contact.geom1
            else:
                continue
            touching.append(model.body(int(model.geom_bodyid[other])).name)
        opposing = any('left_thumb' in name for name in touching) and any(
            any('left_' + digit in name for digit in ('index', 'middle', 'ring', 'pinky'))
            for name in touching)
        samples.append([time, *data.xpos[receiver], opposing, 'table' in touching])
    hold = np.asarray(samples)[520:]
    rise = float(hold[:, 3].min() - initial[2])
    opposing = float(hold[:, 4].mean())
    drift = float(np.linalg.norm(hold[:, 1:3] - initial[:2], axis=1).max())
    passed = (penetration <= .001 and rise > .04 and opposing >= .9 and drift < .015
              and not hold[:, 5].any() and not data.warning.number.any())
    return dict(grasp_weight=weight, initial_penetration_m=penetration,
                minimum_center_rise_m=rise, opposing_contact_fraction=opposing,
                maximum_horizontal_drift_m=drift, table_contact_during_hold=bool(hold[:, 5].any()),
                passed=bool(passed))


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--output', type=Path, required=True)
    arguments = parser.parse_args()
    model = build_fixture()
    report = dict(scope=__doc__, object_attachment=False,
                  robot_model_sha256=hashlib.sha256(MODEL_SOURCE.read_bytes()).hexdigest(),
                  task_scene_sha256=hashlib.sha256(TASK_SOURCE.read_bytes()).hexdigest(),
                  criteria=dict(minimum_center_rise_m=.04, minimum_opposing_contact_fraction=.9,
                                maximum_horizontal_drift_m=.015, hold_seconds=3.4),
                  cases=[run_case(model, weight) for weight in (.3, .4, .6)])
    arguments.output.parent.mkdir(parents=True, exist_ok=True)
    arguments.output.write_text(json.dumps(report, indent=2))
    print(json.dumps(report['cases'], indent=2))
