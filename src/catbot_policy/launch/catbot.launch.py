"""Standalone launch, deliberately Pi-gateway-only for hardware.

The default hardware backend delegates to the Pi-only gateway launch
(catbot_supervisor_pi rpi.launch.py, Pi workspace only) and starts no
policy node: policy always runs on the Orin (physical_orin scenario /
catbot_supervisor_orin orin.launch.py). This file is retained as the
standalone Pi gateway entry point, not as a way to run policy on the
Pi. The simulation backend keeps its local (Orin) policy path.
"""

from importlib.util import find_spec
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from catbot_policy.configuration import POLICY_DEFAULTS, POLICY_PARAMETERS
from catbot_supervisor_orin.pi_launch_arguments import PI_LAUNCH_ARGUMENT_NAMES
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
    Shutdown,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

from catbot_description import default_mapping_path

# pull_policy.py selects this link after a successful download/export/load.
# Set this variable to another directory to choose a fixed policy instead.
POLICY_ROOT_DIR = Path(find_spec("catbot_policy").origin).resolve().parents[1]
POLICY_BUNDLE = str(POLICY_ROOT_DIR / "artifacts/selected/bundle")


def _pi_gateway(context: object) -> list:
    """Include the Pi gateway with explicit overrides only.

    Unset Pi launch arguments are omitted so the Pi launch applies
    its own defaults (ros2 launch catbot_supervisor_pi
    rpi.launch.py --show-args on the Pi).
    """
    if LaunchConfiguration("backend").perform(context) != "hardware":
        return []
    overrides = {
        name: LaunchConfiguration(name).perform(context)
        for name in PI_LAUNCH_ARGUMENT_NAMES
        if LaunchConfiguration(name).perform(context)
    }
    return [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                str(
                    Path(get_package_share_directory("catbot_supervisor_pi"))
                    / "launch"
                    / "rpi.launch.py"
                )
            ),
            launch_arguments={
                "mapping_file": LaunchConfiguration("mapping_file"),
                "network_interface": LaunchConfiguration("network_interface"),
                **overrides,
            }.items(),
        )
    ]


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "backend", default_value="hardware", choices=["hardware", "simulation"]
            ),
            *[
                DeclareLaunchArgument(
                    name,
                    default_value=str(default).lower()
                    if isinstance(default, bool)
                    else str(default),
                )
                for name, default in {
                    **POLICY_DEFAULTS,
                    "policy_bundle": POLICY_BUNDLE,
                    "mapping_file": str(default_mapping_path()),
                }.items()
                if name != "simulation_mode"
            ],
            DeclareLaunchArgument("network_interface", default_value="eth0"),
            *[
                DeclareLaunchArgument(
                    name,
                    default_value="",
                    description=(
                        "Pi launch override; unset uses the Pi default "
                        "(ros2 launch catbot_supervisor_pi "
                        "rpi.launch.py --show-args)"
                    ),
                )
                for name in PI_LAUNCH_ARGUMENT_NAMES
            ],
            OpaqueFunction(function=_pi_gateway),
            Node(
                condition=IfCondition(
                    PythonExpression(
                        ["'", LaunchConfiguration("backend"), "' == 'simulation'"]
                    )
                ),
                package="catbot_sim",
                executable="simulation",
                parameters=[{"mapping_file": LaunchConfiguration("mapping_file")}],
                output="screen",
                on_exit=Shutdown(),
            ),
            Node(
                condition=IfCondition(
                    PythonExpression(
                        ["'", LaunchConfiguration("backend"), "' == 'simulation'"]
                    )
                ),
                package="catbot_policy",
                executable="policy",
                output="screen",
                parameters=[
                    {
                        **{
                            name: ParameterValue(
                                LaunchConfiguration(name),
                                value_type=type(POLICY_DEFAULTS[name]),
                            )
                            for name in POLICY_PARAMETERS
                            if name != "simulation_mode"
                        },
                        "simulation_mode": ParameterValue(
                            PythonExpression(
                                [
                                    "'",
                                    LaunchConfiguration("backend"),
                                    "' == 'simulation'",
                                ]
                            ),
                            value_type=bool,
                        ),
                    }
                ],
                on_exit=Shutdown(),
            ),
        ]
    )
