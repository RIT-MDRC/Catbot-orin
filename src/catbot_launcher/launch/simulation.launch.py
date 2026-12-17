"""Compatibility alias: now runs simulation_orin exactly.

This file previously selected the Pi-hosted simulation_pi scenario. That
scenario was removed 2026-12-11 (policy always runs on the Orin), so the
alias was retargeted to simulation_orin -- local Orin policy plus local
simulation supervisor, no camera, no Pi connection -- rather than deleted,
so existing `ros2 launch catbot_launcher simulation.launch.py` invocations
keep working with the Orin-only behavior.
"""

from catbot_launcher.scenarios import build_launch


def generate_launch_description() -> object:
    return build_launch("simulation_orin")
