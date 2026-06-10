from pathlib import Path
import xml.etree.ElementTree as ET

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
from simulator_server.runtime.dm_control_runtime import DmControlRuntime


def test_runtime_composes_task_bodies_with_robot_mjcf(tmp_path: Path):
    robot_dir = tmp_path / "robot"
    robot_dir.mkdir()
    robot_xml = robot_dir / "robot.xml"
    robot_xml.write_text(
        """
<mujoco model="robot">
  <compiler angle="radian" meshdir="meshes/"/>
  <worldbody>
    <body name="base_link"/>
  </worldbody>
</mujoco>
""".strip(),
        encoding="utf-8",
    )
    task_dir = tmp_path / "tasks" / "pick_place"
    task_dir.mkdir(parents=True)
    task_config_path = task_dir / "task.yaml"
    task_config_path.write_text("scene_body_path: scene.xml\n", encoding="utf-8")
    (task_dir / "scene.xml").write_text(
        """
<mujoco model="pick_place_scene_bodies">
  <worldbody>
    <body name="pick_place_table"/>
    <body name="pick_place_primary_object"/>
  </worldbody>
</mujoco>
""".strip(),
        encoding="utf-8",
    )
    robot_config = tmp_path / "robot.yaml"
    robot_config.write_text("control_joint_names: [joint_a]\n", encoding="utf-8")

    runtime = DmControlRuntime(_app_config(tmp_path, robot_config, robot_xml))
    runtime._current_robot_type = "test_robot"
    composed_path = runtime._resolve_mjcf_path(
        {
            "task_type": "pick_place",
            "scene_id": "pick_place_dm_control",
            "scene_body_path": "scene.xml",
            "config_path": str(task_config_path),
        }
    )

    root = ET.parse(composed_path).getroot()
    body_names = [body.get("name") for body in root.find("worldbody").findall("body")]
    assert root.find("compiler").get("meshdir") == str((robot_dir / "meshes").resolve())
    assert "base_link" in body_names
    base_link = root.find("worldbody").find("body[@name='base_link']")
    table = root.find("worldbody").find("body[@name='pick_place_table']")
    object_body = root.find("worldbody").find("body[@name='pick_place_primary_object']")
    assert "pick_place_table" in body_names
    assert "pick_place_primary_object" in body_names
    assert base_link.get("pos") == "0 0 0.25"
    assert table.get("pos") is None
    assert object_body.get("pos") is None
    ground = root.find("worldbody").find("geom[@name='ground']")
    assert ground is not None
    assert ground.get("type") == "plane"
    assert ground.get("size") == "3 3 .01"
    assert ground.get("material") == "grid"
    asset = root.find("asset")
    assert asset.find("texture[@name='grid']").get("builtin") == "checker"
    assert asset.find("material[@name='grid']").get("texture") == "grid"


def test_runtime_adds_ground_to_robot_only_mjcf(tmp_path: Path):
    robot_dir = tmp_path / "robot"
    robot_dir.mkdir()
    robot_xml = robot_dir / "robot.xml"
    robot_xml.write_text(
        """
<mujoco model="robot">
  <compiler angle="radian" meshdir="meshes/"/>
  <worldbody>
    <body name="base_link"/>
  </worldbody>
</mujoco>
""".strip(),
        encoding="utf-8",
    )
    robot_config = tmp_path / "robot.yaml"
    robot_config.write_text("control_joint_names: [joint_a]\n", encoding="utf-8")

    runtime = DmControlRuntime(_app_config(tmp_path, robot_config, robot_xml))
    runtime._current_robot_type = "test_robot"
    prepared_path = runtime._resolve_mjcf_path({"task_type": "empty"})

    root = ET.parse(prepared_path).getroot()
    base_link = root.find("worldbody").find("body[@name='base_link']")
    ground = root.find("worldbody").find("geom[@name='ground']")
    assert base_link.get("pos") == "0 0 0.25"
    assert ground is not None
    assert ground.get("type") == "plane"
    assert ground.get("size") == "3 3 .01"
    assert ground.get("material") == "grid"


def _app_config(tmp_path: Path, robot_config: Path, robot_xml: Path) -> AppConfig:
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
            source=robot_xml,
            upstream_reference=robot_xml,
            actuator_mode="position",
            base_offset=(0.0, 0.0, 0.25),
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
                source=robot_xml,
                upstream_reference=robot_xml,
                actuator_mode="position",
                base_offset=(0.0, 0.0, 0.25),
                robot_type="test_robot",
            )
        },
    )
