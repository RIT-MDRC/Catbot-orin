"""Orin owns policy process lifetime and optional allowlisted jobs.

Only launched in the catbot-orin workspace, which owns catbot_policy;
this import is intentionally not available on the Pi.
"""

from catbot_policy.configuration import POLICY_DEFAULTS
from catbot_supervisor.launch_helpers import declare_defaults, parameters_from
from catbot_supervisor_orin.configuration import ORIN_DEFAULTS
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    defaults = {
        name: value
        for name, value in POLICY_DEFAULTS.items()
        if name not in ("action_session", "simulation_mode")
    }
    defaults.update(ORIN_DEFAULTS)
    return LaunchDescription(
        [
            *declare_defaults(defaults),
            Node(
                package="catbot_supervisor_orin",
                executable="orin",
                output="screen",
                parameters=[parameters_from(defaults)],
            ),
        ]
    )
