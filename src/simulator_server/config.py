from __future__ import annotations

import argparse
import math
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

    def __post_init__(self) -> None:
        if not math.isfinite(self.timestep) or self.timestep <= 0:
            raise ValueError("simulation.timestep must be finite and positive")
        if not math.isfinite(self.physics_rate_hz) or self.physics_rate_hz < 0:
            raise ValueError("simulation.physics_rate_hz must be finite and non-negative")
        if self.physics_rate_hz > 0 and not math.isclose(
            self.timestep * self.physics_rate_hz, 1.0, rel_tol=1e-6
        ):
            raise ValueError(
                "simulation.physics_rate_hz must equal 1 / simulation.timestep "
                "when using one physics step per cycle (or be 0 to use timestep)"
            )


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
    motion_status_topic: str = "/motion/status"
    motion_status_rate_hz: float = 10.0
    fake_joint_data_topic: str = "/joint_data"
    fake_teleoperation_switch_service: str = "/switch_teleoperation"
    fake_base_joint_names: tuple[str, ...] = (
        "linear", "linear_y", "angular", "linear_scale", "angular_scale"
    )

    def __post_init__(self) -> None:
        if not self.fake_joint_data_topic or not self.fake_teleoperation_switch_service:
            raise ValueError("fake-joints topic and switch service must be non-empty")
        if (
            any(not isinstance(name, str) or not name for name in self.fake_base_joint_names)
            or len(set(self.fake_base_joint_names)) != len(self.fake_base_joint_names)
        ):
            raise ValueError("ros.fake_base_joint_names must contain unique non-empty names")
        if self.enabled and (
            self.fake_joint_data_topic.lstrip("/") == self.joint_data_topic.lstrip("/")
        ):
            raise ValueError("ROS joint command topics must differ for the two message types")
        if self.enabled and (
            self.fake_teleoperation_switch_service.lstrip("/")
            == self.teleoperation_switch_service.lstrip("/")
        ):
            raise ValueError("ROS teleoperation switch services must differ")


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
    base_offset: tuple[float, float, float]
    robot_type: str = ""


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
    robot_assets: dict[str, RobotAssetConfig]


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
    robot_assets_data = data.get("robot_assets", {}) or {}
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
        local_robot_config = (config_path.parent.parent / teleop_robot_config).resolve()
        teleop_robot_config = (
            local_robot_config
            if local_robot_config.is_file()
            else (teleop_root / teleop_robot_config).resolve()
        )

    default_robot_asset = _robot_asset_config(
        robot_asset,
        config_path=config_path,
        teleop_root=teleop_root,
        default_robot_type=robot_asset.get("robot_type", "CASBOT_02_7DA"),
    )
    robot_assets = {
        default_robot_asset.robot_type: default_robot_asset,
    }
    for robot_type, value in robot_assets_data.items():
        if not isinstance(value, dict):
            raise ValueError(f"robot_assets.{robot_type} must be a mapping")
        robot_assets[robot_type] = _robot_asset_config(
            value,
            config_path=config_path,
            teleop_root=teleop_root,
            default_robot_type=robot_type,
        )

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
            joint_data_topic=ros.get(
                "joint_data_topic", "/control_mux/input/teleop/joint_cmd"
            ),
            joint_states_topic=ros.get("joint_states_topic", "/joint_states"),
            joint_state_rate_hz=float(ros.get("joint_state_rate_hz", 50)),
            joint_states_publish_joints=ros.get("joint_states_publish_joints", "control"),
            teleoperation_switch_service=ros.get(
                "teleoperation_switch_service",
                "/motion/upper_body_debug",
            ),
            joint_command_mode=ros.get("joint_command_mode", "position"),
            joint_data_requires_names=bool(ros.get("joint_data_requires_names", True)),
            command_application=ros.get("command_application", "actuator_control"),
            accept_joint_data_only_when_teleoperation_enabled=bool(
                ros.get("accept_joint_data_only_when_teleoperation_enabled", True)
            ),
            on_disable=ros.get("on_disable", "hold_last_target"),
            motion_status_topic=ros.get("motion_status_topic", "/motion/status"),
            motion_status_rate_hz=float(ros.get("motion_status_rate_hz", 10.0)),
            fake_joint_data_topic=ros.get("fake_joint_data_topic", "/joint_data"),
            fake_teleoperation_switch_service=ros.get(
                "fake_teleoperation_switch_service", "/switch_teleoperation"
            ),
            fake_base_joint_names=_fake_base_joint_names(ros),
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
            source=default_robot_asset.source,
            upstream_reference=default_robot_asset.upstream_reference,
            actuator_mode=default_robot_asset.actuator_mode,
            base_offset=default_robot_asset.base_offset,
            robot_type=default_robot_asset.robot_type,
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
        robot_assets=robot_assets,
    )


def _fake_base_joint_names(ros: dict[str, Any]) -> tuple[str, ...]:
    names = ros.get("fake_base_joint_names", RosConfig.fake_base_joint_names)
    if not isinstance(names, (list, tuple)):
        raise ValueError("ros.fake_base_joint_names must be a list")
    return tuple(names)


def _robot_asset_config(
    data: dict[str, Any],
    *,
    config_path: Path,
    teleop_root: Path,
    default_robot_type: str,
) -> RobotAssetConfig:
    source = Path(data.get("source", "assets/robots/robot.xml"))
    if not source.is_absolute():
        source = (config_path.parent.parent / source).resolve()

    upstream_reference = Path(data.get("upstream_reference", ""))
    if upstream_reference and not upstream_reference.is_absolute():
        upstream_reference = (teleop_root / upstream_reference).resolve()

    return RobotAssetConfig(
        source=source,
        upstream_reference=upstream_reference,
        actuator_mode=data.get("actuator_mode", "position"),
        base_offset=_vector3(data.get("base_offset", [0.0, 0.0, 0.0])),
        robot_type=data.get("robot_type", default_robot_type),
    )


def _vector3(value: Any) -> tuple[float, float, float]:
    if not isinstance(value, (list, tuple)) or len(value) != 3:
        raise ValueError("base_offset must be a 3D vector")
    return (float(value[0]), float(value[1]), float(value[2]))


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
        default="CASBOT_02_7DA",
        help="Robot type label to use when --viewer or --viewer-only is set.",
    )
    return parser.parse_args()
