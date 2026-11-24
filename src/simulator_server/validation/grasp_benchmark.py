"""Replay archived joint targets on the frozen, complete Pick Place scene.

This is an approximate physics replay: ROS records do not contain an exact
MuJoCo integration checkpoint or the Simulator's command-application tick.
Only initial state is restored; thereafter the free object evolves physically.
"""
from dataclasses import asdict, dataclass
import hashlib
import json
from pathlib import Path
import tempfile
import xml.etree.ElementTree as ET
import zipfile

import mujoco
import numpy as np
from dm_control import mujoco as dm_mujoco

from simulator_server.control.finger_motion import FingerTargetLimiter
from simulator_server.robots.robot_config import read_robot_config
from simulator_server.runtime.dm_control_runtime import DmControlRuntime
from simulator_server.tasks.pick_place import PickPlaceTaskAdapter


@dataclass(frozen=True)
class ReplayCase:
    name: str = 'baseline'
    object_dx_m: float = 0.
    object_dy_m: float = 0.
    wrist_yaw_delta_rad: float = 0.
    wrist_pitch_delta_rad: float = 0.
    command_delay_s: float = 0.
    open_hand_control: bool = False


@dataclass(frozen=True)
class ReplayCriteria:
    initial_penetration_limit_m: float = .001
    object_clearance_m: float = .02
    minimum_airborne_duration_s: float = 3.
    minimum_transport_m: float = .08
    minimum_release_duration_s: float = .25
    minimum_opposing_contact_fraction: float = .9
    maximum_initial_feedback_offset_ms: float = 20.
    baseline_max_trajectory_error_m: float = .01


def local_cases():
    """A declared local envelope, not a claim about arbitrary grasp poses."""
    return [ReplayCase(),
        ReplayCase('object_x_minus_2mm', object_dx_m=-.002),
        ReplayCase('object_x_plus_2mm', object_dx_m=.002),
        ReplayCase('object_y_minus_2mm', object_dy_m=-.002),
        ReplayCase('object_y_plus_2mm', object_dy_m=.002),
        ReplayCase('wrist_yaw_minus_1deg', wrist_yaw_delta_rad=-np.pi / 180),
        ReplayCase('wrist_yaw_plus_1deg', wrist_yaw_delta_rad=np.pi / 180),
        ReplayCase('wrist_pitch_minus_1deg', wrist_pitch_delta_rad=-np.pi / 180),
        ReplayCase('wrist_pitch_plus_1deg', wrist_pitch_delta_rad=np.pi / 180),
        ReplayCase('commands_early_5ms', command_delay_s=-.005),
        ReplayCase('commands_late_5ms', command_delay_s=.005)]


def load_lines(path):
    return [json.loads(line) for line in Path(path).read_text().splitlines() if line.strip()]


def sha256(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def _joint_timestamp_ms(row):
    stamp = row['message']['header']['stamp']
    return stamp['timestamp_ns'] / 1e6


def map_command_times(commands, states):
    wall_times = np.array([state['timestamp_utc_ms'] for state in states], dtype=float)
    sim_times = np.array([state['sim_time'] for state in states], dtype=float)
    if (len(states) < 2 or not np.isfinite(wall_times).all() or not np.isfinite(sim_times).all()
            or np.any(np.diff(wall_times) <= 0) or np.any(np.diff(sim_times) <= 0)):
        raise ValueError('Simulation source UTC and sim_time must increase strictly')
    command_times = np.array([_joint_timestamp_ms(row) for row in commands])
    if not len(command_times) or not np.isfinite(command_times).all() or np.any(np.diff(command_times) < 0):
        raise ValueError('Command source timestamps must be finite and ordered')
    return np.interp(command_times, wall_times, sim_times)


def _trial_reference(directory):
    references = []
    for path in (directory.parent / 'session_records').glob('*.json'):
        record = json.loads(path.read_text())
        payload = json.loads(record.get('payload_json', '{}'))
        if payload.get('phase') == 'acquisition_trial' and payload.get('trial_id') == directory.name:
            references.append((path, json.loads(payload['simulation_snapshot_json'])))
    if len(references) != 1:
        raise ValueError('Require exactly one frozen simulation reference for this Trial')
    return references[0]


def extract_verified(reference, destination, archive_root=None):
    archive_path = (Path(archive_root) / (reference['snapshot_id'] + '.zip')
                    if archive_root else Path(reference['archive_path']))
    if sha256(archive_path) != reference['archive_sha256']:
        raise ValueError('Frozen simulation archive hash mismatch')
    destination = Path(destination).resolve()
    with zipfile.ZipFile(archive_path) as archive:
        raw_manifest = archive.read('manifest.json')
        if (hashlib.sha256(raw_manifest).hexdigest() != reference['snapshot_id']
                or json.loads(raw_manifest) != reference['manifest']):
            raise ValueError('Frozen simulation manifest mismatch')
        for name, digest in reference['manifest']['files'].items():
            path = (destination / name).resolve()
            if Path(name).is_absolute() or not path.is_relative_to(destination):
                raise ValueError('Unsafe frozen asset path')
            content = archive.read(name)
            if hashlib.sha256(content).hexdigest() != digest:
                raise ValueError('Frozen asset member hash mismatch: ' + name)
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_bytes(content)
    return archive_path


def compose_frozen_scene(directory, metadata, robot_configuration):
    """Use the same scene placement/ground helpers as production, in memory."""
    root_directory = Path(directory).resolve()
    robot_path = root_directory / metadata['model_file']
    root = ET.parse(robot_path).getroot()
    DmControlRuntime._make_robot_meshdir_absolute(root, robot_path)
    DmControlRuntime._offset_worldbody_bodies(root.find('worldbody'), robot_configuration['asset']['base_offset'])
    task_path = root_directory / metadata['task_directory'] / metadata['effective_task_config']['scene_body_path']
    root.find('worldbody').extend(list(ET.parse(task_path).getroot().find('worldbody')))
    DmControlRuntime._ensure_ground_plane(root)
    return ET.tostring(root, encoding='unicode')


def _object_position(state, object_id):
    pose = next(item['pose'] for item in state['object_poses'] if item['object_id'] == object_id)
    return [pose['position'].get(axis, 0.) for axis in 'xyz']


def grasp_weight_audit(commands, gesture_path):
    import yaml
    configuration = yaml.safe_load(Path(gesture_path).read_text())
    names = configuration['joints']['right_end_effector']
    gesture = configuration['parameters']['gesture']['grasp']
    opened = np.asarray(gesture['open'][11:])
    direction = np.asarray(gesture['close'][11:]) - opened
    targets = []
    for row in commands:
        message = row['message']
        positions = dict(zip(message['name'], message['position'], strict=True))
        if all(name in positions for name in names):
            targets.append([positions[name] for name in names])
    targets = np.asarray(targets)
    weights = (targets - opened) @ direction / (direction @ direction)
    residuals = np.max(np.abs(targets - (opened + weights[:, None] * direction)), axis=1)
    settled = np.abs(targets[:, 0] - opened[0]) < .01
    return {'gesture_config_sha256': sha256(gesture_path), 'declared_gesture': 'grasp',
            'inferred_weight_max': float(weights.max()),
            'settled_finger_target_fit_max_rad': float(residuals[settled].max()) if settled.any() else None,
            'note': 'Fit verifies recorded targets against the declared grasp; targets themselves are replayed unchanged.'}


class RecordedGrasp:
    def __init__(self, trial_directory, *, archive_root=None):
        import yaml
        self.directory = Path(trial_directory).resolve()
        self.context = json.loads((self.directory / 'context.json').read_text())
        if self.context['task_type'] != 'pick_place':
            raise ValueError('This grasp outcome benchmark currently supports Pick Place only')
        self.states = [row['sample'] for row in load_lines(self.directory / 'simulation/state.jsonl')]
        self.commands = load_lines(self.directory / 'ros/teleop_joint_data.jsonl')
        self.feedback = load_lines(self.directory / 'ros/robot_state.jsonl')
        if (self.context['trial_id'] != self.directory.name
                or any(state['trial_id'] != self.directory.name for state in self.states)
                or any(row['trial_id'] != self.directory.name for row in self.commands + self.feedback)):
            raise ValueError('Trial identity mismatch in archived replay inputs')
        self.command_sim_times = map_command_times(self.commands, self.states)
        self.reference_path, self.reference = _trial_reference(self.directory)
        self.temporary = tempfile.TemporaryDirectory(prefix='research-grasp-replay-')
        try:
            frozen = Path(self.temporary.name)
            self.archive_path = extract_verified(self.reference, frozen, archive_root)
            self.metadata = self.reference['manifest']['metadata']
            self.robot_configuration = read_robot_config(frozen / self.metadata['robot_config_file'])
            self.robot_yaml = yaml.safe_load((frozen / self.metadata['robot_config_file']).read_text())
            self.xml = compose_frozen_scene(frozen, self.metadata, self.robot_yaml)
            self.timestep = self.metadata['effective_app_config']['simulation']['timestep']
            self.task_configuration = self.metadata['effective_task_config']
            self.object_id = self.task_configuration['primary_object_id']
        except Exception:
            self.temporary.cleanup()
            raise

    def close(self):
        self.temporary.cleanup()

    def _initialize(self, physics, case):
        model = physics.model.ptr
        data = physics.data.ptr
        start_wall = self.states[0]['timestamp_utc_ms']
        times = np.array([_joint_timestamp_ms(row) for row in self.feedback])
        nearest = int(np.argmin(np.abs(times - start_wall)))
        message = self.feedback[nearest]['message']
        for name, position in self.robot_configuration.initial_joint_positions.items():
            data.qpos[model.joint(name).qposadr[0]] = position
        for name, position, velocity in zip(message['name'], message['position'], message['velocity'], strict=True):
            joint = model.joint(name)
            data.qpos[joint.qposadr[0]] = position
            data.qvel[joint.dofadr[0]] = velocity
        for item in self.states[0]['object_poses']:
            definition = next(obj for obj in self.task_configuration['objects'] if obj['object_id'] == item['object_id'])
            body = model.body(definition['body_name'])
            if model.body_jntnum[body.id] and model.jnt_type[body.jntadr[0]] == mujoco.mjtJoint.mjJNT_FREE:
                address = model.jnt_qposadr[body.jntadr[0]]
                data.qpos[address:address + 3] = [item['pose']['position'].get(axis, 0.) for axis in 'xyz']
                data.qpos[address + 3:address + 7] = [item['pose']['rotation'].get(axis, 0.) for axis in 'wxyz']
        body_id = model.body(self.task_configuration['primary_object_body']).id
        address = model.jnt_qposadr[model.body_jntadr[body_id]]
        data.qpos[address] += case.object_dx_m
        data.qpos[address + 1] += case.object_dy_m
        data.time = self.states[0]['sim_time']
        data.ctrl[:] = data.qpos[model.jnt_qposadr[model.actuator_trnid[:, 0]]]
        mujoco.mj_forward(model, data)
        return float(times[nearest] - start_wall)

    def run(self, case=ReplayCase(), criteria=ReplayCriteria()):
        physics = dm_mujoco.Physics.from_xml_string(self.xml)
        try:
            return self._run(physics, case, criteria)
        finally:
            physics.free()

    def _run(self, physics, case, criteria):
        model = physics.model.ptr
        data = physics.data.ptr
        model.opt.timestep = self.timestep
        initial_feedback_delta_ms = self._initialize(physics, case)
        object_body = model.body(self.task_configuration['primary_object_body']).id
        table_body = model.body(self.task_configuration['support_surface_body']).id
        table_geom = model.geom(self.task_configuration['drop_failure']['table_geom']).id
        table_top = float(data.geom_xpos[table_geom, 2] + model.geom_size[table_geom, 2])
        object_geoms = np.flatnonzero(model.geom_bodyid == object_body)
        finger_ids = [[model.actuator(name + '_position').id for name in self.robot_configuration.discrete_joint_names
                       if name.startswith(side + '_')] for side in ('left', 'right')]
        limiter = FingerTargetLimiter(self.robot_configuration.finger_motion, finger_ids, data.ctrl)
        requested = data.ctrl.copy()
        groups = np.concatenate(finger_ids)
        task = PickPlaceTaskAdapter(self.task_configuration)
        task.reset(self.context, int(self.task_configuration.get('random_seed', 0)))
        task.start_trial(data.time)
        initial = data.xpos[object_body].copy()
        initial_penetration = max([0.] + [-float(contact.dist) for contact in data.contact
            if object_body in model.geom_bodyid[[contact.geom1, contact.geom2]]
            and any('right_' in model.body(int(body)).name for body in model.geom_bodyid[[contact.geom1, contact.geom2]])])
        command_index = 0
        trace = []
        peak_torque = 0.
        closing_indices = [model.actuator('right_' + finger + '_' + part + '_joint_position').id
                           for finger in ('index', 'middle', 'ring', 'pinky') for part in ('proximal', 'distal')]
        right_flexion_indices = closing_indices + [model.actuator('right_thumb_' + part + '_joint_position').id
                                                  for part in ('proximal', 'distal')]
        while data.time < self.states[-1]['sim_time'] - 1e-8:
            while (command_index < len(self.commands)
                   and self.command_sim_times[command_index] + case.command_delay_s <= data.time):
                message = self.commands[command_index]['message']
                for name, value in zip(message['name'], message['position'], strict=True):
                    if name == 'right_wrist_yaw_joint':
                        value += case.wrist_yaw_delta_rad
                    elif name == 'right_wrist_pitch_joint':
                        value += case.wrist_pitch_delta_rad
                    requested[model.actuator(name + '_position').id] = value
                command_index += 1
            if case.open_hand_control:
                requested[right_flexion_indices] = 0.
            data.ctrl[:] = limiter.apply(requested, self.timestep)
            mujoco.mj_step(model, data)
            mujoco.mj_forward(model, data)
            task.after_step(physics)
            peak_torque = max(peak_torque, float(np.max(np.abs(data.actuator_force[groups]))))
            centers = data.geom_xpos[object_geoms, 2]
            extents = np.sum(np.abs(data.geom_xmat[object_geoms].reshape(-1, 3, 3)[:, 2, :]) * model.geom_size[object_geoms], axis=1)
            bottom = float(np.min(centers - extents))
            touching_bodies = set()
            for contact in data.contact:
                if contact.dist <= 0 and contact.efc_address >= 0 and object_body in model.geom_bodyid[[contact.geom1, contact.geom2]]:
                    touching_bodies.update(model.body(int(body)).name for body in model.geom_bodyid[[contact.geom1, contact.geom2]])
            opposing = (any('right_thumb' in body for body in touching_bodies)
                        and any(any('right_' + name in body for name in ('index', 'middle', 'ring', 'pinky')) for body in touching_bodies))
            table_contact = model.body(table_body).name in touching_bodies
            # An open command is a release intention, not an object-state write.
            open_intent = bool(np.max(np.abs(requested[closing_indices])) < .05)
            trace.append([float(data.time), *data.xpos[object_body].tolist(), bottom, opposing, table_contact,
                          open_intent, float(np.linalg.norm(data.cvel[object_body, 3:6]))])
        actual = np.array([[state['sim_time'], *_object_position(state, self.object_id)] for state in self.states])
        values = np.asarray(trace)
        comparison = np.stack([np.interp(values[:, 0], actual[:, 0], actual[:, i]) for i in (1, 2, 3)], axis=1)
        errors = np.linalg.norm(values[:, 1:4] - comparison, axis=1)
        outcome = evaluate_trace(values, table_top, criteria,
                                 velocity_threshold=self.task_configuration['velocity_threshold'])
        reasons = []
        if initial_penetration > criteria.initial_penetration_limit_m:
            reasons.append('invalid_initial_object_hand_penetration')
        if abs(initial_feedback_delta_ms) > criteria.maximum_initial_feedback_offset_ms:
            reasons.append('initial_robot_feedback_too_far_from_checkpoint')
        if task.task_state != 'success':
            reasons.append('production_task_not_successful')
        if not outcome['passed']:
            reasons.extend(outcome['failure_reasons'])
        if case.name == 'baseline' and float(errors.max()) > criteria.baseline_max_trajectory_error_m:
            reasons.append('baseline_recorded_trajectory_mismatch')
        if data.warning.number.any() or not np.isfinite(data.qpos).all() or not np.isfinite(data.qvel).all():
            reasons.append('physics_warning_or_nonfinite_state')
        result = {'case': asdict(case), 'passed': not reasons, 'failure_reasons': reasons,
                  'initial_object_hand_penetration_m': initial_penetration,
                  'initial_feedback_source_delta_ms': initial_feedback_delta_ms,
                  'task_state': task.task_state, 'task_reason': task.task_payload.get('reason'),
                  'outcome': outcome, 'max_center_rise_m': float(values[:, 3].max() - initial[2]),
                  'trajectory_error_max_m': float(errors.max()), 'trajectory_error_median_m': float(np.median(errors)),
                  'peak_finger_actuator_torque_nm': peak_torque, 'warnings': data.warning.number.tolist(),
                  'command_count_applied': command_index, 'object_attachment': False,
                  'criteria': asdict(criteria), 'compiled_parameters': compiled_parameters(model, groups, table_geom)}
        return result


def evaluate_trace(values, table_top, criteria, *, velocity_threshold=.02):
    """Separate successful transport/release from contact-pair diagnostics."""
    raised = values[:, 4] > table_top + criteria.object_clearance_m
    longest = 0.
    segment_start = None
    segment_minimum = None
    segment_maximum = None
    transport = 0.
    for row, airborne in zip(values, raised, strict=True):
        if airborne:
            if segment_start is None:
                segment_start = row[0]
                segment_minimum = row[1:3].copy()
                segment_maximum = row[1:3].copy()
            segment_minimum = np.minimum(segment_minimum, row[1:3])
            segment_maximum = np.maximum(segment_maximum, row[1:3])
            longest = max(longest, float(row[0] - segment_start))
            transport = max(transport, float(np.linalg.norm(segment_maximum - segment_minimum)))
        else:
            segment_start = None
    after_flight = np.maximum.accumulate(raised)
    released = (after_flight & (values[:, 6] > 0) & (values[:, 7] > 0)
                & (values[:, 5] == 0) & (values[:, 8] <= velocity_threshold))
    release_longest = 0.
    start = None
    for row, stable in zip(values, released, strict=True):
        if stable:
            if start is None:
                start = row[0]
            release_longest = max(release_longest, float(row[0] - start))
        else:
            start = None
    reasons = []
    if longest < criteria.minimum_airborne_duration_s:
        reasons.append('insufficient_airborne_hold')
    if transport < criteria.minimum_transport_m:
        reasons.append('insufficient_airborne_transport')
    if release_longest < criteria.minimum_release_duration_s:
        reasons.append('no_stable_table_release_after_lift')
    opposing_fraction = float(values[raised, 5].mean()) if raised.any() else 0.
    if opposing_fraction < criteria.minimum_opposing_contact_fraction:
        reasons.append('insufficient_opposing_contact_while_airborne')
    return {'passed': not reasons, 'failure_reasons': reasons, 'longest_airborne_sim_seconds': longest,
            'airborne_horizontal_bbox_span_m': transport, 'stable_open_release_sim_seconds': release_longest,
            'opposing_contact_fraction_while_airborne': opposing_fraction}


def compiled_parameters(model, finger_ids, table_geom):
    joints = model.actuator_trnid[finger_ids, 0]
    hand_geoms = [i for i in range(model.ngeom) if model.geom_contype[i]
                  and any('_' + finger + '_' in model.body(int(model.geom_bodyid[i])).name
                          for finger in ('thumb', 'index', 'middle', 'ring', 'pinky'))]
    return {'robot_model_nq': model.nq, 'actuator_count': model.nu, 'mocap_body_count': model.nmocap,
            'equality_count': model.neq, 'timestep_s': float(model.opt.timestep),
            'integrator': int(model.opt.integrator), 'cone': int(model.opt.cone), 'impratio': float(model.opt.impratio),
            'finger_gains': np.unique(model.actuator_gainprm[finger_ids, 0]).tolist(),
            'finger_damping': np.unique(model.dof_damping[model.jnt_dofadr[joints]]).tolist(),
            'finger_force_ranges': np.unique(model.actuator_forcerange[finger_ids], axis=0).tolist(),
            'finger_friction': np.unique(model.geom_friction[hand_geoms], axis=0).tolist(),
            'finger_condim': np.unique(model.geom_condim[hand_geoms]).tolist(),
            'finger_solref': np.unique(model.geom_solref[hand_geoms], axis=0).tolist(),
            'finger_solimp': np.unique(model.geom_solimp[hand_geoms], axis=0).tolist(),
            'finger_priority': np.unique(model.geom_priority[hand_geoms]).tolist(),
            'table_geom_type': int(model.geom_type[table_geom]), 'table_geom_size': model.geom_size[table_geom].tolist(),
            'table_priority': int(model.geom_priority[table_geom]), 'table_solref': model.geom_solref[table_geom].tolist(),
            'table_solimp': model.geom_solimp[table_geom].tolist()}
