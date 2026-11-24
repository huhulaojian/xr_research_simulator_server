"""Run isolated, scene-consistent approximate replays of recorded Pick Place Trials."""
import argparse
import json
from pathlib import Path

from simulator_server.validation.grasp_benchmark import (
    RecordedGrasp, ReplayCase, grasp_weight_audit, local_cases, sha256,
)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--trial-dir', action='append', type=Path, required=True)
    parser.add_argument('--gesture-config', type=Path, required=True)
    parser.add_argument('--archive-root', type=Path)
    parser.add_argument('--baseline-only', action='store_true')
    parser.add_argument('--output', type=Path, required=True)
    arguments = parser.parse_args()
    trials = []
    for directory in arguments.trial_dir:
        replay = RecordedGrasp(directory, archive_root=arguments.archive_root)
        try:
            cases = [replay.run(case) for case in ([ReplayCase()] if arguments.baseline_only else local_cases())]
            trial = {'trial_id': directory.name, 'frozen_snapshot_id': replay.reference['snapshot_id'],
                     'archive_sha256': replay.reference['archive_sha256'],
                     'input_sha256': {str(path.relative_to(directory)): sha256(path) for path in
                         (directory / 'simulation/state.jsonl', directory / 'ros/teleop_joint_data.jsonl',
                          directory / 'ros/robot_state.jsonl')},
                     'gesture': grasp_weight_audit(replay.commands, arguments.gesture_config), 'cases': cases,
                     'passed': sum(case['passed'] for case in cases), 'total': len(cases)}
            trials.append(trial)
            print(json.dumps({key: trial[key] for key in ('trial_id', 'passed', 'total')}), flush=True)
        finally:
            replay.close()
    report = {'schema_version': 'recorded_grasp_benchmark_v1', 'trials': trials,
              'scope': 'Two recorded operator trajectories and declared local perturbations; no population or arbitrary-pose claim',
              'limitations': ['Approximate initial checkpoint: nearest measured robot feedback; unrecorded joints retain model defaults',
                             'Command application timing reconstructed from same-host source UTC and simulation time, not captured tick IDs',
                             'Already admitted ROS joint targets are replayed; no replacement for live tracking protection or XR validation',
                             'Simulated seconds; per-case criteria are declared engineering checks, not frozen participant inclusion rules'],
              'object_pose_written_after_initialization': False, 'object_attachment': False,
              'production_control_parameters_modified': False,
              'passed': sum(trial['passed'] for trial in trials), 'total': sum(trial['total'] for trial in trials)}
    arguments.output.parent.mkdir(parents=True, exist_ok=True)
    arguments.output.write_text(json.dumps(report, ensure_ascii=False, indent=2) + '\n')
    return 0 if report['passed'] == report['total'] else 1


if __name__ == '__main__':
    raise SystemExit(main())
