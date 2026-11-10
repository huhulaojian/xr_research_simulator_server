from __future__ import annotations

import json
from typing import Any

from google.protobuf.json_format import MessageToDict
from google.protobuf.message import Message

from simulator_server.generated import research_simulation_pb2 as pb
from simulator_server.core.events import SimulationEvent
from simulator_server.runtime.base import (
    ContactState,
    ObjectConfigState,
    ObjectPoseState,
    PoseState,
    RobotConfigState,
    RobotJointState,
    SceneConfigState,
    SimulationFrame,
)


def message_to_dict(message: Message) -> dict[str, Any]:
    try:
        return MessageToDict(
            message,
            preserving_proto_field_name=True,
            including_default_value_fields=True,
        )
    except TypeError:
        return MessageToDict(message, preserving_proto_field_name=True)


def ack(ok: bool, message: str = "") -> pb.Ack:
    return pb.Ack(ok=ok, message=message)


def scene_config_to_pb(scene: SceneConfigState) -> pb.SceneConfig:
    return pb.SceneConfig(
        scene_id=scene.scene_id,
        task_type=scene.task_type,
        robot_type=scene.robot_type,
        robot_config=robot_config_to_pb(scene.robot_config),
        objects=[object_config_to_pb(obj) for obj in scene.objects],
    )


def robot_config_to_pb(robot: RobotConfigState) -> pb.RobotConfig:
    return pb.RobotConfig(
        robot_type=robot.robot_type,
        joint_names=robot.joint_names,
        joint_min=robot.joint_min,
        joint_max=robot.joint_max,
    )


def object_config_to_pb(obj: ObjectConfigState) -> pb.ObjectConfig:
    return pb.ObjectConfig(
        object_id=obj.object_id,
        semantic_type=obj.semantic_type,
        body_name=obj.body_name,
        initial_pose=pose_to_pb(obj.initial_pose),
    )


def pose_to_pb(pose: PoseState) -> pb.Pose:
    return pb.Pose(
        position=pb.Vector3(
            x=pose.position[0],
            y=pose.position[1],
            z=pose.position[2],
        ),
        rotation=pb.Quaternion(
            x=pose.rotation[0],
            y=pose.rotation[1],
            z=pose.rotation[2],
            w=pose.rotation[3],
        ),
    )


def frame_to_pb(
    frame: SimulationFrame,
    *,
    include_robot: bool = True,
    include_objects: bool = True,
    include_contacts: bool = True,
) -> pb.SimulationStateFrame:
    return pb.SimulationStateFrame(
        trial_id=frame.trial_id,
        sequence=frame.sequence,
        sim_time=frame.sim_time,
        timestamp_utc_ms=frame.timestamp_utc_ms,
        robot=robot_state_to_pb(frame.robot) if include_robot and frame.robot is not None else None,
        object_poses=[object_pose_to_pb(obj) for obj in frame.object_poses] if include_objects else [],
        contacts=[contact_to_pb(contact) for contact in frame.contacts] if include_contacts else [],
        task_metrics=pb.TaskMetrics(
            task_state=frame.task_state,
            payload_json=json.dumps(frame.task_payload, ensure_ascii=True, sort_keys=True),
        ),
    )


def robot_state_to_pb(robot: RobotJointState | None) -> pb.RobotJointState:
    if robot is None:
        return pb.RobotJointState()
    return pb.RobotJointState(
        joint_names=robot.joint_names,
        qpos=robot.qpos,
        qvel=robot.qvel,
    )


def object_pose_to_pb(obj: ObjectPoseState) -> pb.ObjectPose:
    return pb.ObjectPose(object_id=obj.object_id, pose=pose_to_pb(obj.pose))


def contact_to_pb(contact: ContactState) -> pb.ContactState:
    return pb.ContactState(
        contact_id=contact.contact_id,
        body_a=contact.body_a,
        body_b=contact.body_b,
        object_id_a=contact.object_id_a,
        object_id_b=contact.object_id_b,
        position=pb.Vector3(
            x=contact.position[0],
            y=contact.position[1],
            z=contact.position[2],
        ),
        normal=pb.Vector3(
            x=contact.normal[0],
            y=contact.normal[1],
            z=contact.normal[2],
        ),
        normal_force=contact.normal_force,
    )


def event_to_pb(event: SimulationEvent) -> pb.TaskEvent:
    return pb.TaskEvent(
        trial_id=event.trial_id,
        sequence=event.sequence,
        sim_time=event.sim_time,
        timestamp_utc_ms=event.timestamp_utc_ms,
        event_type=event.event_type,
        reason=event.reason,
        actor_id=event.actor_id,
        target_object_id=event.target_object_id,
        payload_json=json.dumps(event.payload, ensure_ascii=True, sort_keys=True),
    )
