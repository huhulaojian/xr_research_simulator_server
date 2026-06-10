from simulator_server.config import load_config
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
