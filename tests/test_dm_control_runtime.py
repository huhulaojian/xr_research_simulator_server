from pathlib import Path

import numpy as np

from simulator_server.config import (
    AppConfig,
    ControlConfig,
    RobotAssetConfig,
    RosConfig,
    SceneCompositionConfig,
    ServerConfig,
    SimulationConfig,
    TelemetryConfig,
    TeleopServerConfig,
)
from simulator_server.control.command import CommandBufferSnapshot
from simulator_server.runtime.base import (
    ObjectConfigState,
    PoseState,
    RobotConfigState,
    SceneConfigState,
)
from simulator_server.runtime.dm_control_runtime import DmControlRuntime


class _FakeData:
    def __init__(self):
        self.ctrl = np.array([0.0, 0.0, 0.0], dtype=np.float64)


class _FakePhysics:
    def __init__(self):
        self.data = _FakeData()


def test_runtime_builds_full_action_from_control_joint_command(tmp_path: Path):
    robot_config = tmp_path / "robot.yaml"
    robot_config.write_text(
        "control_joint_names: [joint_a, joint_b]\n",
        encoding="utf-8",
    )
    runtime = DmControlRuntime(_app_config(tmp_path, robot_config))
    runtime.physics = _FakePhysics()
    runtime._actuator_ids_by_joint = {"joint_a": 2, "joint_b": 0}

    action = runtime._build_action(
        CommandBufferSnapshot(
            target_positions=[0.2, -0.4],
            stale=False,
            teleoperation_enabled=True,
            last_received_monotonic=1.0,
            last_reject_reason="",
        )
    )

    assert action.tolist() == [-0.4, 0.0, 0.2]


def test_runtime_applies_yaml_initial_pose_to_freejoint_object(tmp_path: Path):
    robot_config = tmp_path / "robot.yaml"
    robot_config.write_text(
        "control_joint_names: [joint_a]\n",
        encoding="utf-8",
    )
    runtime = DmControlRuntime(_app_config(tmp_path, robot_config))
    runtime.physics = _FreeJointPhysics()
    runtime.current_scene = SceneConfigState(
        scene_id="scene",
        task_type="pick_place",
        robot_type="test_robot",
        robot_config=RobotConfigState(
            robot_type="test_robot",
            joint_names=[],
            joint_min=[],
            joint_max=[],
        ),
        objects=[
            ObjectConfigState(
                object_id="cube",
                semantic_type="task_object",
                body_name="cube",
                initial_pose=PoseState(
                    position=(1.0, 2.0, 3.0),
                    rotation=(0.1, 0.2, 0.3, 0.9),
                ),
            ),
            ObjectConfigState(
                object_id="table",
                semantic_type="table",
                body_name="table",
                initial_pose=PoseState(
                    position=(9.0, 9.0, 9.0),
                    rotation=(0.0, 0.0, 0.0, 1.0),
                ),
            ),
        ],
    )

    runtime._apply_object_initial_poses()

    assert runtime.physics.data.qpos.tolist() == [1.0, 2.0, 3.0, 0.9, 0.1, 0.2, 0.3]
    assert runtime.physics.data.qvel.tolist() == [0.0] * 6
    assert runtime.physics.forward_called is True


class _FreeJointData:
    def __init__(self):
        self.ctrl = np.array([], dtype=np.float64)
        self.qpos = np.zeros(7, dtype=np.float64)
        self.qvel = np.ones(6, dtype=np.float64)


class _FreeJointModel:
    def __init__(self):
        self.njnt = 1
        self.body_jntadr = np.array([0, 0], dtype=np.int32)
        self.body_jntnum = np.array([1, 0], dtype=np.int32)
        self.jnt_qposadr = np.array([0], dtype=np.int32)
        self.jnt_dofadr = np.array([0], dtype=np.int32)


class _FreeJointPhysics:
    def __init__(self):
        self.model = _FreeJointModel()
        self.data = _FreeJointData()
        self.forward_called = False

    def name2id(self, name, kind):
        if kind == "body" and name == "cube":
            return 0
        if kind == "body" and name == "table":
            return 1
        raise ValueError(name)

    def forward(self):
        self.forward_called = True


def _app_config(tmp_path: Path, robot_config: Path) -> AppConfig:
    return AppConfig(
        server=ServerConfig(host="localhost", simulation_port=50062),
        simulation=SimulationConfig(
            timestep=0.005,
            physics_rate_hz=200,
            default_stream_rate_hz=60,
            max_stream_rate_hz=120,
            asset_root=tmp_path,
            headless=True,
            fixed_step_loop=True,
        ),
        ros=RosConfig(
            enabled=False,
            require_ros=False,
            start_node_on_server_start=False,
            joint_data_topic="/joint_data",
            joint_states_topic="/joint_states",
            joint_state_rate_hz=50,
            joint_states_publish_joints="control",
            teleoperation_switch_service="/switch_teleoperation",
            joint_command_mode="position",
            joint_data_requires_names=True,
            command_application="actuator_control",
            accept_joint_data_only_when_teleoperation_enabled=True,
            on_disable="hold_last_target",
        ),
        teleop_server=TeleopServerConfig(
            root=tmp_path,
            robot_config=robot_config,
            joint_names_source="control_joint_names",
            require_joint_name_alignment=True,
        ),
        robot_asset=RobotAssetConfig(
            source=tmp_path / "robot.xml",
            upstream_reference=tmp_path / "upstream.xml",
            actuator_mode="position",
            base_offset=(0.0, 0.0, 0.0),
        ),
        control=ControlConfig(
            mode="position",
            max_target_jump=0.25,
            command_timeout_sec=0.25,
            timeout_behavior="hold_last_target",
            require_actuators=True,
            actuator_joints="control",
            uncontrolled_joint_behavior="weak_hold",
        ),
        scene_composition=SceneCompositionConfig(
            fixed_base=True,
        ),
        telemetry=TelemetryConfig(enabled=False, event_address="localhost:50063"),
        tasks={"registry": {}},
        robot_assets={
            "test_robot": RobotAssetConfig(
                source=tmp_path / "robot.xml",
                upstream_reference=tmp_path / "upstream.xml",
                actuator_mode="position",
                base_offset=(0.0, 0.0, 0.0),
                robot_type="test_robot",
            )
        },
    )
