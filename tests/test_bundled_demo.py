import pytest

from linker_sim_viser.config import config_dir, load_robot_config
from linker_sim_viser.doctor import DEMO, check_model
from linker_sim_viser.episode import load_episode


@pytest.mark.parametrize("config", sorted((config_dir() / "robots").glob("*.yaml")), ids=lambda p: p.stem)
def test_asset_contract(config):
    check_model(load_robot_config(config), meshes=False)


def test_demo_drives_left_hand():
    robot = load_robot_config(config_dir() / "robots/a7_lite_l6_dc.yaml")
    ep = load_episode(DEMO, robot)
    assert ep.n_frames == 121 and len(ep.joint_positions) == 26
    assert ep.hand_sdk["left"][60, 2] == 0
    assert ep.hand_sdk["left"][0, 2] == ep.hand_sdk["left"][-1, 2] == 255
