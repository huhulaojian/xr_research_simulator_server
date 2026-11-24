"""Scene parity, archive provenance, timing and false-positive guards for replay."""
import asyncio
import hashlib
import json
from pathlib import Path
from types import SimpleNamespace
import zipfile

import numpy as np
import pytest
import yaml
from dm_control import mujoco as dm_mujoco

from simulator_server.main import _build_components
from simulator_server.validation.grasp_benchmark import (
    ReplayCriteria, compose_frozen_scene, evaluate_trace, extract_verified,
    grasp_weight_audit, local_cases, map_command_times,
)


def test_source_clock_mapping_ignores_telemetry_receipt_delay_and_unity_clock():
    commands = [{'message': {'header': {'stamp': {'timestamp_ns': 1_050_000_000}}},
                 'server_received_timestamp_ms': 9000}]
    states = [{'timestamp_utc_ms': 1000, 'sim_time': 7.}, {'timestamp_utc_ms': 1100, 'sim_time': 7.1}]
    assert map_command_times(commands, states).tolist() == pytest.approx([7.05])


@pytest.mark.parametrize('wall,simulation', [([1000, 1000], [7, 8]), ([1001, 1000], [7, 8]),
    ([1000, 1001], [8, 7]), ([1000, float('nan')], [7, 8])])
def test_unordered_or_nonfinite_simulation_clocks_are_rejected(wall, simulation):
    states = [dict(timestamp_utc_ms=timestamp, sim_time=simtime) for timestamp, simtime in zip(wall, simulation)]
    with pytest.raises(ValueError):
        map_command_times([], states)


def snapshot(tmp_path, name='assets/model.xml', content=b'<mujoco/>', digest=None):
    manifest = {'files': {name: digest or hashlib.sha256(content).hexdigest()}}
    raw = json.dumps(manifest, sort_keys=True, separators=(',', ':')).encode()
    identifier = hashlib.sha256(raw).hexdigest()
    path = tmp_path / (identifier + '.zip')
    with zipfile.ZipFile(path, 'w') as archive:
        archive.writestr('manifest.json', raw)
        archive.writestr(name, content)
    return {'manifest': manifest, 'snapshot_id': identifier, 'archive_path': str(path),
            'archive_sha256': hashlib.sha256(path.read_bytes()).hexdigest()}


def test_replay_extracts_only_hash_verified_frozen_files(tmp_path):
    reference = snapshot(tmp_path)
    extract_verified(reference, tmp_path / 'output')
    assert (tmp_path / 'output/assets/model.xml').read_bytes() == b'<mujoco/>'


@pytest.mark.parametrize('defect', ['archive_hash', 'member_hash', 'traversal'])
def test_frozen_assets_cannot_silently_fall_back_to_current_source(tmp_path, defect):
    reference = snapshot(tmp_path, name='../outside' if defect == 'traversal' else 'model.xml',
                         digest='wrong' if defect == 'member_hash' else None)
    if defect == 'archive_hash':
        reference['archive_sha256'] = 'wrong'
    with pytest.raises(ValueError):
        extract_verified(reference, tmp_path / 'output')
    assert not (tmp_path / 'outside').exists()


def successful_trace():
    values = np.zeros((501, 9))
    values[:, 0] = np.arange(501) * .01
    values[:, 3] = 1.05
    values[:, 4] = 1.02
    values[50:401, 3:5] += .1
    values[50:401, 5] = 1  # Real opposing contacts throughout the airborne phase.
    values[50:401, 1] = np.linspace(0, .1, 351)
    values[401:, 6:8] = 1  # Table contact and open command; speed remains zero.
    return values


def test_controlled_placement_passes_without_requiring_a_free_drop():
    values = successful_trace()
    assert evaluate_trace(values, 1.02, ReplayCriteria())['passed']


@pytest.mark.parametrize('defect', ['never_lifted', 'thrown_without_contact', 'closed_at_goal', 'stuck_after_open', 'too_brief'])
def test_task_goal_overlap_alone_does_not_prove_stable_grasp_and_release(defect):
    values = successful_trace()
    if defect == 'never_lifted':
        values[:, 4] = 1.02
    elif defect == 'thrown_without_contact':
        values[:, 5] = 0
    elif defect == 'closed_at_goal':
        values[:, 7] = 0
    elif defect == 'stuck_after_open':
        values[401:, 5] = 1
    else:
        values[200:401, 4] = 1.02
    assert not evaluate_trace(values, 1.02, ReplayCriteria())['passed']


def test_grip_weight_audit_uses_continuous_recorded_targets_in_named_joint_order():
    path = Path(__file__).parents[2] / 'xr_teleop_server_lite/configs/end_effectors/brainco_hand.yaml'
    if not path.exists():
        pytest.skip('Sibling gesture configuration absent; CLI accepts an explicit path')
    configuration = yaml.safe_load(path.read_text())
    names = configuration['joints']['right_end_effector']
    gesture = configuration['parameters']['gesture']['grasp']
    opened = np.array(gesture['open'][11:])
    delta = np.array(gesture['close'][11:]) - opened
    commands = [{'message': {'name': names[::-1], 'position': (opened + weight * delta)[::-1].tolist()}}
                for weight in (.64, .69)]
    result = grasp_weight_audit(commands, path)
    assert result['inferred_weight_max'] == pytest.approx(.69)
    assert result['settled_finger_target_fit_max_rad'] < 1e-12


def test_frozen_scene_composition_matches_complete_production_model_and_materials():
    root = Path(__file__).parents[1]
    components = _build_components(SimpleNamespace(config=str(root / 'configs/simulator_server.yaml')))
    asyncio.run(components.engine.load_task('CASBOT_02_7DA', 'pick_place'))
    config_path = root / 'configs/robot_c02_brainco_arms.yaml'
    robot_config = yaml.safe_load(config_path.read_text())
    metadata = {'model_file': robot_config['asset']['source'], 'task_directory': 'assets/tasks/pick_place',
                'effective_task_config': components.runtime.task.task_config}
    xml = compose_frozen_scene(root, metadata, robot_config)
    replay = dm_mujoco.Physics.from_xml_string(xml)
    try:
        expected = components.runtime.physics.model.ptr
        actual = replay.model.ptr
        assert (actual.nq, actual.nu, actual.nbody, actual.ngeom) == (expected.nq, expected.nu, expected.nbody, expected.ngeom)
        assert actual.nmocap == actual.neq == 0
        for field in ('geom_type', 'geom_size', 'geom_pos', 'geom_friction', 'geom_solref', 'geom_solimp',
                      'geom_priority', 'geom_condim', 'actuator_forcerange', 'actuator_gainprm', 'dof_damping'):
            np.testing.assert_array_equal(getattr(actual, field), getattr(expected, field))
    finally:
        replay.free()


def test_declared_local_envelope_has_unique_names_and_only_one_factor_changes():
    cases = local_cases()
    assert len(cases) == 11
    assert len({case.name for case in cases}) == 11
    for case in cases[1:]:
        assert sum(value != 0 for value in (case.object_dx_m, case.object_dy_m,
            case.wrist_yaw_delta_rad, case.wrist_pitch_delta_rad, case.command_delay_s)) == 1
