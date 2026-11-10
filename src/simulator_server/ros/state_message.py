"""ROS simulation-state wire schema. Independent of the simulation gRPC contract."""
import json
from dataclasses import asdict


def vector(value):
    return dict(zip("xyz", value))


def simulation_state_payload(frame):
    return {
        "schema_version": "simulation_state_v1",
        "coordinate_space": "mujoco_world_flu",
        "trial_id": frame.trial_id, "sequence": frame.sequence,
        "sim_time": frame.sim_time, "timestamp_utc_ms": frame.timestamp_utc_ms,
        "object_poses": [{"object_id": item.object_id, "pose": {
            "position": vector(item.pose.position), "rotation": dict(zip("xyzw", item.pose.rotation))}}
            for item in frame.object_poses],
        "contacts": [{**asdict(item), "position": vector(item.position), "normal": vector(item.normal)}
                     for item in frame.contacts],
        "task_metrics": {"task_state": frame.task_state,
                         "payload_json": json.dumps(frame.task_payload, separators=(",", ":"), allow_nan=False)},
    }
