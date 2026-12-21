"""Orin owns the deployed robot; tests validate behavior, not current dimensions."""

from catbot_description import foundation_config, load_profile, to_mapping
from tests.paths import PROJECT_ROOT_DIR


def test_owned_profile_is_valid_and_provides_all_hardware_io():
    path = PROJECT_ROOT_DIR / "src/catbot_launcher/config/robot.json"
    profile = load_profile(path)
    mapping = to_mapping(profile)
    hardware = foundation_config({"robot_profile": "default"}, profile)
    assert len(mapping["actuator_names"]) == 12
    assert set(hardware["actuator"]) == set(mapping["actuator_names"])
    assert all(
        joint["mc"]["bus"] in hardware["can_bus"]
        for joint in profile["joints"].values()
    )
    assert all(v > 0 for v in profile["model"]["torso_half_size_m"])
