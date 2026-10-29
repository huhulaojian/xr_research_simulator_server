from dataclasses import replace

import pytest

from simulator_server.config import load_config
from simulator_server.robots.teleop_config import load_teleop_robot_config
from simulator_server.robots.validation import validate_robot_asset
from simulator_server.runtime.dm_control_runtime import DmControlRuntime


def test_fixed_base_lives_in_scene_composition_config():
    config = load_config("configs/simulator_server.yaml")

    assert config.scene_composition.fixed_base is True


def test_robot_assets_are_keyed_by_robot_type():
    config = load_config("configs/simulator_server.yaml")

    assert "CASBOT_02_7DA" in config.robot_assets
    assert config.robot_assets["CASBOT_02_7DA"].source == config.robot_asset.source


def test_robot_base_offset_lives_on_robot_asset_config():
    config = load_config("configs/simulator_server.yaml")

    assert config.robot_assets["CASBOT_02_7DA"].base_offset == (0.0, 0.0, 0.88)


def test_unknown_robot_type_is_rejected():
    config = load_config("configs/simulator_server.yaml")
    runtime = DmControlRuntime(config)

    try:
        runtime._robot_asset("unknown_robot")
    except ValueError as exc:
        assert "Unknown robot_type: unknown_robot" in str(exc)
    else:
        raise AssertionError("unknown robot_type was not rejected")


def test_default_config_loads_local_joint_map_and_validates_actuators():
    config = load_config("configs/simulator_server.yaml")
    joints = load_teleop_robot_config(config.teleop_server).control_joint_names
    assert config.teleop_server.robot_config.name == "robot_c02_brainco_arms.yaml"
    assert len(joints) == 38
    validate_robot_asset(config.robot_asset.source, joints, require_actuators=True)


def test_relative_robot_config_falls_back_to_teleop_root(tmp_path):
    upstream = tmp_path / "upstream"
    upstream.mkdir()
    (upstream / "robot.yaml").write_text("control_joint_names: [joint_a]\n")
    config_dir = tmp_path / "sim" / "configs"
    config_dir.mkdir(parents=True)
    path = config_dir / "simulator.yaml"
    path.write_text(f"teleop_server:\n  root: {upstream}\n  robot_config: robot.yaml\n")
    assert load_config(path).teleop_server.robot_config == upstream / "robot.yaml"


def test_default_config_exposes_both_ros_transports():
    config = load_config("configs/simulator_server.yaml").ros
    assert config.joint_data_topic == "/control_mux/input/teleop/joint_cmd"
    assert config.teleoperation_switch_service == "/motion/upper_body_debug"
    assert config.fake_joint_data_topic == "/joint_data"
    assert config.fake_teleoperation_switch_service == "/switch_teleoperation"
    assert config.fake_base_joint_names == (
        "linear", "linear_y", "angular", "linear_scale", "angular_scale"
    )


def test_ros_transport_names_and_base_mapping_are_configurable(tmp_path):
    path = tmp_path / "simulator.yaml"
    path.write_text("""ros:
  fake_joint_data_topic: /custom/commands
  fake_teleoperation_switch_service: /custom/enable
  fake_base_joint_names: [base_x, base_y, base_z]
""")
    config = load_config(path).ros
    assert config.fake_joint_data_topic == "/custom/commands"
    assert config.fake_teleoperation_switch_service == "/custom/enable"
    assert config.fake_base_joint_names == ("base_x", "base_y", "base_z")


@pytest.mark.parametrize("names", ["linear", ["linear", "linear"], [""], [1]])
def test_invalid_fake_base_names_are_rejected(tmp_path, names):
    import yaml

    path = tmp_path / "simulator.yaml"
    path.write_text(yaml.safe_dump({"ros": {"fake_base_joint_names": names}}))
    with pytest.raises(ValueError, match="fake_base_joint_names"):
        load_config(path)


@pytest.mark.parametrize("field, value", [
    ("fake_joint_data_topic", "control_mux/input/teleop/joint_cmd"),
    ("fake_teleoperation_switch_service", "motion/upper_body_debug"),
])
def test_ros_transport_endpoint_collisions_are_rejected(field, value):
    config = load_config("configs/simulator_server.yaml").ros
    with pytest.raises(ValueError, match="must differ"):
        replace(config, **{field: value})
