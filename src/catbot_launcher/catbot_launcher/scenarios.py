"""Single source of launch defaults, placement and topic wiring."""

import json
import math
import os
import shlex
from pathlib import Path
from typing import Any

import yaml
from catbot_policy.artifacts import available_models, resolve_downloaded
from catbot_policy.configuration import POLICY_DEFAULTS, POLICY_PARAMETERS
from catbot_policy.worker_launch import WorkerLaunchSpec
from catbot_sim.ground import GROUND_FILTER_DEFAULTS
from catbot_supervisor.rpi_configuration import RPI_DEFAULTS
from foundation.configuration import FOUNDATION_DEFAULTS

from catbot_description import resolve_mapping

SCENARIOS = {
    "physical_pi": ("hardware", "pi", "both"),
    "physical_orin": ("hardware", "orin", None),
    "simulation_pi": ("simulation", "pi", "policy"),
    "simulation_orin": ("simulation", "orin", None),
}
BRIDGE_KEYS = (
    "rollout_repository",
    "run_directory",
    "mapping_file",
    "robot_profile",
    "robot_calibration",
    "robot_description",
    "device",
    "uv_executable",
    "command_timeout",
    "command_timeout_seconds",
    "worker_timeout",
    "worker_environment",
    "worker_sync",
    "visualization_rate",
    "startup_timeout",
    "sensor_timeout",
    "sensor_max_skew",
    "ground_height_offset",
    "estimate_ground_from_depth",
    "depth_topic",
    "camera_info_topic",
    "camera_ground_height",
    "camera_height_frame",
    "contact_height",
    "estimate_contacts",
    "body_from_camera_wxyz",
    "body_from_imu_wxyz",
    "world_frame",
    "imu_mount_from_tf",
    "body_to_camera_xyz",
    "imu_includes_gravity",
    "imu_topic",
    "odom_topic",
    "contact_topic",
    "ground_depth_timeout",
    *GROUND_FILTER_DEFAULTS,
)


def decode_setting(original: Any, value: str) -> Any:
    """Preserve the YAML default's type when applying launch overrides."""
    if isinstance(original, str):
        return value
    parsed = yaml.safe_load(value)
    if isinstance(original, bool):
        if not isinstance(parsed, bool):
            raise ValueError("Boolean launch options must be true or false")  # noqa: TRY004 - invalid protocol value
        return parsed
    if isinstance(original, (list, float, int)):
        items = parsed if isinstance(original, list) else [parsed]
        if not isinstance(items, list) or any(
            isinstance(v, bool)
            or not isinstance(v, (int, float))
            or not math.isfinite(v)
            for v in items
        ):
            raise ValueError("Numeric launch options must contain finite numbers")
        if isinstance(original, list):
            if len(items) != len(original):
                raise ValueError("Array launch options must preserve their length")
            return [float(v) for v in items]
        if isinstance(original, int):
            if parsed != int(parsed):
                raise ValueError("Integer launch options must be integral")
            return int(parsed)
        return float(parsed)
    raise ValueError("Unsupported launch default type")


class ExpandedSettings(dict):
    """Resolve path templates once, including references to other defaults."""

    def __init__(self, raw):
        super().__init__()
        self.raw = raw
        self.active = set()

    def __missing__(self, key):
        if key not in self.raw or key in self.active:
            raise ValueError(f"Unknown or cyclic launch template: {key}")
        self.active.add(key)
        try:
            value = (
                self.raw[key]
                if key == "robot_description" or key.endswith("_json")
                else self.raw[key].format_map(self)
            )
        finally:
            self.active.remove(key)
        self[key] = value
        return value


worker_environment_options = WorkerLaunchSpec.resolve


def build_launch(default_scenario="physical_orin"):
    from ament_index_python.packages import get_package_share_directory
    from launch import LaunchDescription
    from launch.actions import (
        DeclareLaunchArgument,
        ExecuteProcess,
        IncludeLaunchDescription,
        OpaqueFunction,
        Shutdown,
    )
    from launch.launch_description_sources import PythonLaunchDescriptionSource
    from launch.substitutions import LaunchConfiguration
    from launch_ros.actions import Node
    from launch_ros.parameter_descriptions import ParameterValue

    share = Path(get_package_share_directory("catbot_launcher"))
    defaults_path = Path(
        os.environ.get("CATBOT_LAUNCH_DEFAULTS", share / "config/scenarios.yaml")
    )
    defaults = {
        **yaml.safe_load((share / "config/orin_supervisor.yaml").read_text()),
        **yaml.safe_load(defaults_path.read_text()),
    }
    defaults.setdefault("camera_config", str(share / "config/zed_policy.yaml"))
    for key in ("robot_profile", "robot_calibration", "robot_description"):
        defaults.setdefault(key, "auto" if key == "robot_profile" else "")
    for key, value in POLICY_DEFAULTS.items():
        defaults.setdefault(key, value)
    defaults.setdefault("enable_camera", "auto")
    defaults.setdefault("enable_diagnostics", True)
    defaults.setdefault("diagnostics_stream_timeout", 2.0)
    defaults.setdefault("diagnostics_frame_timeout", 10.0)
    defaults.setdefault("start_pi", True)
    defaults.setdefault(
        "remote_ros_overlay",
        "/home/{remote_user}/.local/share/catbot/ros/install/setup.bash",
    )
    defaults.setdefault("remote_network_interface", "eth0")
    pi_defaults = {
        **RPI_DEFAULTS,
        **FOUNDATION_DEFAULTS,
        "hardware_config_file": "",
        "protocol_config_file": "",
    }
    for key, value in pi_defaults.items():
        defaults.setdefault("rpi_" + key, value)
    defaults.setdefault("imu_mount_from_tf", True)
    defaults.setdefault("world_frame", "map")
    defaults.setdefault("camera_ground_height", 0.0)
    defaults.setdefault("estimate_ground_from_depth", False)
    defaults.setdefault("ground_depth_timeout", 0.75)
    for key, value in GROUND_FILTER_DEFAULTS.items():
        defaults.setdefault(key, value)
    defaults.setdefault("camera_height_frame", "{camera_name}_camera_center")
    defaults.setdefault("enable_camera_calibration", True)
    defaults.setdefault("camera_calibration_file", "")
    defaults.setdefault(
        "camera_calibration_output", "~/.config/catbot/camera_calibration.json"
    )
    defaults.setdefault("camera_frame", "{camera_name}_camera_link")
    defaults.setdefault("depth_topic", "/{camera_name}/zed_node/depth/depth_registered")
    defaults.setdefault(
        "camera_info_topic", "/{camera_name}/zed_node/depth/camera_info"
    )
    declarations = [
        DeclareLaunchArgument(
            "scenario", default_value=default_scenario, choices=list(SCENARIOS)
        )
    ]
    for key, value in defaults.items():
        encoded = (
            yaml.safe_dump(value, default_flow_style=True).split("\n...")[0].strip()
            if not isinstance(value, str)
            else value
        )
        declarations.append(DeclareLaunchArgument(key, default_value=encoded))

    def start(context):
        name = LaunchConfiguration("scenario").perform(context)
        backend, policy_host, remote_role = SCENARIOS[name]
        if name == "physical_pi":
            raise ValueError(
                "physical_pi is deprecated; start the Pi supervisor independently and use physical_orin"
            )
        raw = {key: LaunchConfiguration(key).perform(context) for key in defaults}
        expanded = ExpandedSettings(raw)
        values: dict[str, Any] = {}
        for key, original in defaults.items():
            value = expanded[key]
            values[key] = decode_setting(original, value)
        if values["robot_profile"] == "auto":
            values["robot_profile"] = (
                ""
                if values["mapping_file"] or values["robot_description"]
                else str(share / "config/robot.json")
            )
        description = None
        if not values["mapping_file"] or any(
            values[key]
            for key in ("robot_profile", "robot_calibration", "robot_description")
        ):
            _, description = resolve_mapping(
                values["mapping_file"],
                values["robot_profile"],
                values["robot_calibration"],
                values["robot_description"],
            )
        if description:
            values["robot_description"] = json.dumps(description)
            values["robot_profile"] = values["robot_calibration"] = ""
        if values["run_id"] or values["checkpoint"]:
            selected = resolve_downloaded(
                values["policy_artifacts_directory"],
                values["run_id"],
                values["checkpoint"],
                entity=values["policy_entity"],
                project=values["policy_project"],
            )
            values["run_directory"] = str(selected)
            values["policy_bundle"] = str(selected / "bundle")
            # Pin the same checkpoint on the Pi, even if it has newer local downloads.
            source = json.loads((selected / "bundle/source.json").read_text())
            values["run_id"] = source["run"]
            values["checkpoint"] = source["checkpoint"]
        if not (Path(values["run_directory"]).expanduser() / "config.json").is_file():
            raise ValueError(
                f"Missing downloaded run: {values['run_directory']}\n"
                + available_models(values["policy_artifacts_directory"])
            )
        for key in (
            "policy_bundle",
            "mapping_file",
            "run_directory",
            "rollout_repository",
            "policy_worker_project",
        ):
            if values[key]:
                values[key] = str(Path(values[key]).expanduser())
        if values["camera_calibration_file"]:
            from catbot_sim.camera_calibration import load_calibration

            calibration = load_calibration(
                values["camera_calibration_file"],
                (Path(values["run_directory"]) / "model.xml").read_text(),
            )
            values.update(calibration)
            if description:
                description["sensors"].update(calibration)
        if description:
            values.update(description["sensors"])
            values["robot_description"] = json.dumps(description)
        for device, project, environment, sync in (
            ("device", "rollout_repository", "worker_environment", "worker_sync"),
            (
                "policy_device",
                "policy_worker_project",
                "policy_worker_environment",
                "policy_worker_sync",
            ),
            (
                "remote_policy_device",
                "remote_policy_worker_project",
                "remote_policy_worker_environment",
                "remote_policy_worker_sync",
            ),
        ):
            values[environment], values[sync] = worker_environment_options(
                values[device], values[project], values[environment], values[sync]
            )
            if sync != "worker_sync":
                # Policy nodes accept auto/true/false strings in every launch path.
                values[sync] = str(values[sync]).lower()
        camera = values["enable_camera"]
        if isinstance(camera, bool):
            pass
        elif camera == "auto":
            camera = backend == "hardware"
        elif isinstance(camera, str) and camera.lower() in ("true", "false"):
            camera = camera.lower() == "true"
        else:
            raise ValueError("enable_camera must be auto, true or false")
        actions = [
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(str(share / "launch/main.launch.py")),
                launch_arguments={
                    "enable_camera": str(camera).lower(),
                    "enable_diagnostics": str(values["enable_diagnostics"]).lower(),
                    "monitor_camera": str(camera or backend == "hardware").lower(),
                    "monitor_odometry": str(backend == "hardware").lower(),
                    "monitor_robot": "true",
                    "monitor_motors": str(backend == "hardware").lower(),
                    "imu_topic": values["imu_topic"],
                    "odom_topic": values["odom_topic"],
                    "diagnostics_startup_timeout": str(
                        max(values["startup_timeout"], values["policy_startup_timeout"])
                    ),
                    "diagnostics_stream_timeout": str(
                        values["diagnostics_stream_timeout"]
                    ),
                    "diagnostics_frame_timeout": str(
                        values["diagnostics_frame_timeout"]
                    ),
                    "enable_foxglove": str(values["enable_foxglove"]).lower(),
                    "camera_model": values["camera_model"],
                    "camera_name": values["camera_name"],
                    "serial_number": str(values["serial_number"]),
                    "config_file": values["camera_config"],
                    "foxglove_address": str(values["foxglove_address"]),
                    "foxglove_port": str(values["foxglove_port"]),
                }.items(),
            )
        ]
        if backend == "hardware" and values["enable_camera_calibration"]:
            actions.append(
                Node(
                    package="catbot_sim",
                    executable="camera_calibration",
                    output="screen",
                    parameters=[
                        {
                            **{
                                key: values[key]
                                for key in (
                                    "run_directory",
                                    "mapping_file",
                                    "body_from_camera_wxyz",
                                    "body_to_camera_xyz",
                                    "world_frame",
                                    "camera_frame",
                                    "depth_topic",
                                    "camera_info_topic",
                                    "imu_topic",
                                    "camera_calibration_output",
                                    "camera_ground_height",
                                    "camera_height_frame",
                                )
                            },
                            "robot_description": ParameterValue(
                                values["robot_description"], value_type=str
                            ),
                        }
                    ],
                )
            )
        actions.append(
            Node(
                package="catbot_sim",
                executable="bridge",
                output="screen",
                on_exit=Shutdown(),
                parameters=[
                    {
                        "backend": backend,
                        "managed_policy": backend == "simulation"
                        and policy_host == "orin",
                        **{key: values[key] for key in BRIDGE_KEYS if key in values},
                        "robot_description": ParameterValue(
                            values["robot_description"], value_type=str
                        ),
                    }
                ],
            )
        )
        if policy_host == "orin":
            policy_parameters = {
                **{
                    key: values[key]
                    for key in POLICY_PARAMETERS
                    if key != "simulation_mode"
                },
                "simulation_mode": backend == "simulation",
                "policy_python": ParameterValue(
                    values["policy_python"], value_type=str
                ),
                "policy_worker_environment": ParameterValue(
                    values["policy_worker_environment"], value_type=str
                ),
                "policy_worker_sync": ParameterValue(
                    values["policy_worker_sync"], value_type=str
                ),
            }
            policy_parameters.update(
                robot_description=ParameterValue(
                    values["robot_description"], value_type=str
                ),
                # The shared command_timeout setting belongs to the bridge;
                # the policy's operator-command timeout is configured
                # separately so the two cannot retune each other.
                command_timeout=values["policy_command_timeout"],
                ground_status_enabled=backend == "hardware"
                and values["estimate_ground_from_depth"],
                scenario=name,
                **{
                    key.removeprefix("supervisor_"): values[key]
                    for key in values
                    if key.startswith("supervisor_")
                    and key not in ("supervisor_run_id", "supervisor_git_commit")
                },
                supervisor_run_id=values["supervisor_run_id"],
                git_commit=values["supervisor_git_commit"],
            )
            if backend == "hardware":
                policy_parameters["operator_cmd_topic"] = "/policy/effective_cmd_vel"
            if backend == "simulation":
                # A local gate provides the physical dashboard service lifecycle
                # without a Pi peer or any synthesized hardware readiness.
                policy_parameters["action_timeout"] = values["command_timeout"]
            actions.append(
                Node(
                    package="catbot_supervisor"
                    if backend == "hardware"
                    else "catbot_sim",
                    executable="orin" if backend == "hardware" else "supervisor",
                    prefix=shlex.quote(values["policy_ros_python"]),
                    output="screen",
                    on_exit=Shutdown(),
                    parameters=[policy_parameters],
                )
            )
        if values["start_pi"] and name == "physical_orin":
            if not description and not values["remote_mapping_file"]:
                raise ValueError(
                    "Legacy mapping_file with start_pi requires remote_mapping_file on the Pi"
                )
            actions.append(
                ExecuteProcess(
                    output="screen",
                    on_exit=Shutdown(),
                    cmd=[
                        "ros2",
                        "run",
                        "catbot_sim",
                        "remote",
                        "--role",
                        "supervisor",
                        "--host",
                        values["remote_host"],
                        "--user",
                        values["remote_user"],
                        "--workspace",
                        values["remote_workspace"],
                        "--environment",
                        values["remote_environment"],
                        "--ros-overlay",
                        values["remote_ros_overlay"],
                        "--network-interface",
                        values["remote_network_interface"],
                        "--mapping-file",
                        "" if description else values["remote_mapping_file"],
                        "--robot-description",
                        values["robot_description"],
                        "--rpi-launch-arguments",
                        json.dumps({key: values["rpi_" + key] for key in pi_defaults}),
                    ],
                )
            )
        if remote_role is not None:
            actions.append(
                ExecuteProcess(
                    output="screen",
                    on_exit=Shutdown(),
                    cmd=[
                        "ros2",
                        "run",
                        "catbot_sim",
                        "remote",
                        *[
                            argument
                            for name in POLICY_PARAMETERS
                            if name != "simulation_mode"
                            # Resolve remote_<name>, then policy_<name>
                            # (e.g. policy_command_timeout), then <name>.
                            for value in [
                                values.get(
                                    "remote_" + name,
                                    values.get("policy_" + name, values.get(name)),
                                )
                            ]
                            for argument in (
                                "--" + name.replace("_", "-"),
                                str(value).lower()
                                if isinstance(value, bool)
                                else str(value),
                            )
                        ],
                        "--policy-ros-python",
                        values["remote_policy_ros_python"],
                        "--operator-cmd-topic",
                        "/policy/effective_cmd_vel"
                        if backend == "hardware"
                        else "/policy/cmd_vel",
                        "--role",
                        remote_role,
                        "--host",
                        values["remote_host"],
                        "--user",
                        values["remote_user"],
                        "--workspace",
                        values["remote_workspace"],
                        "--environment",
                        values["remote_environment"],
                    ],
                )
            )
        return actions

    return LaunchDescription([*declarations, OpaqueFunction(function=start)])
