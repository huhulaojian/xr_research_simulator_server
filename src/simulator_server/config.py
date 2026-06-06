from __future__ import annotations

import argparse
from dataclasses import dataclass
from pathlib import Path
from typing import Any

import yaml


@dataclass(frozen=True)
class ServerConfig:
    host: str
    simulation_port: int


@dataclass(frozen=True)
class SimulationConfig:
    timestep: float
    physics_rate_hz: float
    default_stream_rate_hz: float
    max_stream_rate_hz: float
    asset_root: Path
    headless: bool
    fixed_step_loop: bool


@dataclass(frozen=True)
class TelemetryConfig:
    enabled: bool
    event_address: str


@dataclass(frozen=True)
class RosConfig:
    enabled: bool
    require_ros: bool
    start_node_on_server_start: bool
    joint_data_topic: str
    joint_states_topic: str
    joint_state_rate_hz: float
    joint_states_publish_joints: str
    teleoperation_switch_service: str
    joint_command_mode: str
    joint_data_requires_names: bool
    command_application: str
    accept_joint_data_only_when_teleoperation_enabled: bool
    on_disable: str


@dataclass(frozen=True)
class TeleopServerConfig:
    root: Path
    robot_config: Path
    joint_names_source: str
    require_joint_name_alignment: bool


@dataclass(frozen=True)
class RobotAssetConfig:
    source: Path
    upstream_reference: Path
    actuator_mode: str


@dataclass(frozen=True)
class ControlConfig:
    mode: str
    max_target_jump: float
    command_timeout_sec: float
    timeout_behavior: str
    require_actuators: bool
    actuator_joints: str
    uncontrolled_joint_behavior: str


@dataclass(frozen=True)
class SceneCompositionConfig:
    fixed_base: bool


@dataclass(frozen=True)
class AppConfig:
    server: ServerConfig
    simulation: SimulationConfig
    ros: RosConfig
    teleop_server: TeleopServerConfig
    robot_asset: RobotAssetConfig
    control: ControlConfig
    scene_composition: SceneCompositionConfig
    telemetry: TelemetryConfig
    tasks: dict[str, Any]


def load_config(path: str | Path) -> AppConfig:
    config_path = Path(path)
    with config_path.open("r", encoding="utf-8") as f:
        data = yaml.safe_load(f) or {}

    server = data.get("server", {}) or {}
    simulation = data.get("simulation", {}) or {}
    ros = data.get("ros", {}) or {}
    control = data.get("control", {}) or {}
    scene_composition = data.get("scene_composition", {}) or {}
    teleop_server = data.get("teleop_server", {}) or {}
    robot_asset = data.get("robot_asset", {}) or {}
    telemetry = data.get("telemetry", {}) or {}
    tasks = data.get("tasks", {}) or {}

    asset_root = Path(simulation.get("asset_root", "assets"))
    if not asset_root.is_absolute():
        asset_root = (config_path.parent.parent / asset_root).resolve()

    teleop_root = Path(teleop_server.get("root", "../xr_teleop_server_lite"))
    if not teleop_root.is_absolute():
        teleop_root = (config_path.parent.parent / teleop_root).resolve()

    teleop_robot_config = Path(teleop_server.get("robot_config", ""))
    if not teleop_robot_config.is_absolute():
        teleop_robot_config = (teleop_root / teleop_robot_config).resolve()

    robot_asset_source = Path(robot_asset.get("source", "assets/robots/robot.xml"))
    if not robot_asset_source.is_absolute():
        robot_asset_source = (config_path.parent.parent / robot_asset_source).resolve()

    upstream_reference = Path(robot_asset.get("upstream_reference", ""))
    if upstream_reference and not upstream_reference.is_absolute():
        upstream_reference = (teleop_root / upstream_reference).resolve()

    return AppConfig(
        server=ServerConfig(
            host=server.get("host", "0.0.0.0"),
            simulation_port=int(server.get("simulation_port", 50062)),
        ),
        simulation=SimulationConfig(
            timestep=float(simulation.get("timestep", 0.005)),
            physics_rate_hz=float(simulation.get("physics_rate_hz", 200)),
            default_stream_rate_hz=float(simulation.get("default_stream_rate_hz", 60)),
            max_stream_rate_hz=float(simulation.get("max_stream_rate_hz", 120)),
            asset_root=asset_root,
            headless=bool(simulation.get("headless", True)),
            fixed_step_loop=bool(simulation.get("fixed_step_loop", True)),
        ),
        ros=RosConfig(
            enabled=bool(ros.get("enabled", True)),
            require_ros=bool(ros.get("require_ros", True)),
            start_node_on_server_start=bool(ros.get("start_node_on_server_start", True)),
            joint_data_topic=ros.get("joint_data_topic", "/joint_data"),
            joint_states_topic=ros.get("joint_states_topic", "/joint_states"),
            joint_state_rate_hz=float(ros.get("joint_state_rate_hz", 50)),
            joint_states_publish_joints=ros.get("joint_states_publish_joints", "control"),
            teleoperation_switch_service=ros.get(
                "teleoperation_switch_service",
                "/switch_teleoperation",
            ),
            joint_command_mode=ros.get("joint_command_mode", "position"),
            joint_data_requires_names=bool(ros.get("joint_data_requires_names", True)),
            command_application=ros.get("command_application", "actuator_control"),
            accept_joint_data_only_when_teleoperation_enabled=bool(
                ros.get("accept_joint_data_only_when_teleoperation_enabled", True)
            ),
            on_disable=ros.get("on_disable", "hold_last_target"),
        ),
        teleop_server=TeleopServerConfig(
            root=teleop_root,
            robot_config=teleop_robot_config,
            joint_names_source=teleop_server.get("joint_names_source", "control_joint_names"),
            require_joint_name_alignment=bool(
                teleop_server.get("require_joint_name_alignment", True)
            ),
        ),
        robot_asset=RobotAssetConfig(
            source=robot_asset_source,
            upstream_reference=upstream_reference,
            actuator_mode=robot_asset.get("actuator_mode", "position"),
        ),
        control=ControlConfig(
            mode=control.get("mode", "position"),
            max_target_jump=float(control.get("max_target_jump", 0.25)),
            command_timeout_sec=float(control.get("command_timeout_sec", 0.25)),
            timeout_behavior=control.get("timeout_behavior", "hold_last_target"),
            require_actuators=bool(control.get("require_actuators", True)),
            actuator_joints=control.get("actuator_joints", "control"),
            uncontrolled_joint_behavior=control.get("uncontrolled_joint_behavior", "weak_hold"),
        ),
        scene_composition=SceneCompositionConfig(
            fixed_base=bool(scene_composition.get("fixed_base", True)),
        ),
        telemetry=TelemetryConfig(
            enabled=bool(telemetry.get("enabled", False)),
            event_address=telemetry.get("event_address", "localhost:50063"),
        ),
        tasks=tasks,
    )


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="XR Research Simulator Server")
    parser.add_argument(
        "--config",
        default="configs/simulator_server.yaml",
        help="Path to simulator server YAML config.",
    )
    parser.add_argument(
        "--viewer",
        action="store_true",
        help="Launch a dm_control viewer alongside the gRPC/ROS server.",
    )
    parser.add_argument(
        "--viewer-only",
        action="store_true",
        help="Launch only the dm_control viewer without starting gRPC/ROS.",
    )
    parser.add_argument(
        "--viewer-task",
        default="empty",
        help="Task type to load when --viewer or --viewer-only is set.",
    )
    parser.add_argument(
        "--viewer-robot-type",
        default="c02_7dof",
        help="Robot type label to use when --viewer or --viewer-only is set.",
    )
    return parser.parse_args()
