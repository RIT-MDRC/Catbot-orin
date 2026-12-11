"""Compatibility alias for simulation_orin (policy runs on the Orin)."""

from catbot_launcher.scenarios import build_launch


def generate_launch_description():
    return build_launch("simulation_orin")
