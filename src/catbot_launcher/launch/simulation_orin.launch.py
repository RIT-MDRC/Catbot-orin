"""Launch the simulation_orin scenario using shared configuration."""

from catbot_launcher.scenarios import build_launch


def generate_launch_description() -> object:
    return build_launch("simulation_orin")
