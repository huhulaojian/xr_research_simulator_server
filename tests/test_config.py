from simulator_server.config import load_config


def test_fixed_base_lives_in_scene_composition_config():
    config = load_config("configs/simulator_server.yaml")

    assert config.scene_composition.fixed_base is True
