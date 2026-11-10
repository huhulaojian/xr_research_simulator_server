import asyncio
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace

import pytest
import yaml

from simulator_server.config import load_config
from simulator_server.robots.robot_config import load_robot_config
from simulator_server.robots.validation import validate_robot_asset
from simulator_server.runtime.dm_control_runtime import DmControlRuntime


def test_fixed_base_lives_in_scene_composition_config():
    config = load_config("configs/simulator_server.yaml")

    assert config.scene_composition.fixed_base is True


def test_robot_assets_are_keyed_by_robot_type():
    config = load_config("configs/simulator_server.yaml")

    assert "CASBOT_02_7DA" in config.robot_assets
    assert config.default_robot_type == "CASBOT_02_7DA"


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
    joints = load_robot_config(config, config.default_robot_type).control_joint_names
    asset = config.robot_assets[config.default_robot_type]
    assert asset.robot_config.name == "robot_c02_brainco_arms.yaml"
    assert len(joints) == 38
    validate_robot_asset(asset.source, joints, require_actuators=True)


def _write_standalone_config(tmp_path, overrides):
    config_dir = tmp_path / "configs"
    config_dir.mkdir(exist_ok=True)
    (tmp_path / "robot.yaml").write_text(
        "robot_type: test_robot\ncontrol_joint_names: [joint_a]\n"
        "asset:\n  source: robot.xml\n"
    )
    path = config_dir / "simulator.yaml"
    path.write_text(yaml.safe_dump({
        "robots": {"default": "test_robot", "configs": ["robot.yaml"]},
        **overrides,
    }))
    return path


def test_simulator_loads_and_steps_using_only_local_files(tmp_path):
    from simulator_server.main import _build_components

    path = _write_standalone_config(tmp_path, {
        "ros": {"enabled": False}, "tasks": {"registry": {"empty": {}}},
    })
    (tmp_path / "robot.xml").write_text("""<mujoco>
  <worldbody>
    <body name="arm" pos="0 0 1">
      <joint name="joint_a" range="-1 1"/>
      <geom type="capsule" size="0.02 0.1"/>
    </body>
  </worldbody>
  <actuator><position name="joint_a_position" joint="joint_a" kp="100"/></actuator>
</mujoco>""")
    components = _build_components(SimpleNamespace(config=str(path)))
    assert components.config.robot_assets["test_robot"].robot_config == tmp_path / "robot.yaml"
    assert components.config.robot_assets["test_robot"].source == tmp_path / "robot.xml"
    asyncio.run(components.engine.load_task("test_robot", "empty"))
    components.engine.set_teleoperation_enabled(True)
    assert components.command_buffer.submit(["joint_a"], [0.1])
    components.engine._step_locked()
    assert components.engine.get_latest_frame_sync().robot.joint_names == ["joint_a"]


def test_default_config_exposes_both_ros_transports():
    config = load_config("configs/simulator_server.yaml").ros
    assert config.joint_data_topic == "/control_mux/input/teleop/joint_cmd"
    assert config.teleoperation_switch_service == "/motion/upper_body_debug"
    assert config.fake_joint_data_topic == "/joint_data"
    assert config.fake_teleoperation_switch_service == "/switch_teleoperation"
    assert config.fake_base_joint_names == (
        "linear_x", "linear_y", "angular", "linear", "linear_scale", "angular_scale"
    )


def test_ros_transport_names_and_base_mapping_are_configurable(tmp_path):
    path = _write_standalone_config(tmp_path, {"ros": {
        "fake_joint_data_topic": "/custom/commands",
        "fake_teleoperation_switch_service": "/custom/enable",
        "fake_base_joint_names": ["base_x", "base_y", "base_z"],
    }})
    config = load_config(path).ros
    assert config.fake_joint_data_topic == "/custom/commands"
    assert config.fake_teleoperation_switch_service == "/custom/enable"
    assert config.fake_base_joint_names == ("base_x", "base_y", "base_z")


@pytest.mark.parametrize("names", ["linear", ["linear", "linear"], [""], [1]])
def test_invalid_fake_base_names_are_rejected(tmp_path, names):
    path = _write_standalone_config(tmp_path, {"ros": {"fake_base_joint_names": names}})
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


def test_robot_definitions_are_loaded_from_separate_files():
    config = load_config("configs/simulator_server.yaml")
    assert set(config.robot_assets) == {"CASBOT_02_7DA", "CASBOT_W1"}
    c02 = load_robot_config(config, "CASBOT_02_7DA")
    w1 = load_robot_config(config, "CASBOT_W1")
    assert len(c02.control_joint_names) == 38
    assert len(w1.control_joint_names) == 20
    for robot_type, asset in config.robot_assets.items():
        assert asset.robot_config.is_file()
        assert asset.source.is_file()
        joints = load_robot_config(config, robot_type).control_joint_names
        validate_robot_asset(asset.source, joints, require_actuators=True)
    assert config.robot_assets["CASBOT_W1"].base_offset == (0.0, 0.0, 0.0)
    assert w1.joint_state_topics["/joint_state"] is None
    left = set(w1.joint_state_topics["/robot/left/joint_states"])
    right = set(w1.joint_state_topics["/robot/right/joint_states"])
    assert left == {f"left_joint{index}" for index in range(1, 8)}
    assert right == {f"right_joint{index}" for index in range(1, 8)}


def test_robot_catalog_default_selects_its_joint_map(tmp_path):
    config_dir = tmp_path / "configs"
    config_dir.mkdir()
    definitions = [str(path.resolve()) for path in Path("configs").glob("robot_*.yaml")]
    path = config_dir / "simulator.yaml"
    path.write_text(yaml.safe_dump({"robots": {"default": "CASBOT_W1", "configs": definitions}}))
    config = load_config(path)
    assert config.default_robot_type == "CASBOT_W1"
    assert config.robot_assets[config.default_robot_type].robot_config.name == "robot_w1_f90_arms.yaml"


@pytest.mark.parametrize("catalog, error", [
    ({"default": "CASBOT_W1", "configs": []}, "not configured"),
    ({"default": "CASBOT_W1", "configs": "robot.yaml"}, "must be a list"),
    ({"default": "CASBOT_W1", "configs": ["robot.yaml", "robot.yaml"]}, "Duplicate"),
])
def test_invalid_robot_catalog_is_rejected(tmp_path, catalog, error):
    config_dir = tmp_path / "configs"
    config_dir.mkdir()
    (tmp_path / "robot.yaml").write_text("robot_type: CASBOT_W1\nasset:\n  source: robot.xml\n")
    path = config_dir / "simulator.yaml"
    path.write_text(yaml.safe_dump({"robots": catalog}))
    with pytest.raises(ValueError, match=error):
        load_config(path)
