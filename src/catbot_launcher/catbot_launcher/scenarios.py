"""Single source of launch defaults, placement and topic wiring."""

import importlib
import json
import math
import os
import shlex
from collections import UserDict
from dataclasses import dataclass
from pathlib import Path
from typing import TYPE_CHECKING, NamedTuple, cast

if TYPE_CHECKING:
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
    from launch_ros.actions import Node as LaunchNode
    from launch_ros.parameter_descriptions import ParameterValue

import yaml
from catbot_description.validation import json_string
from catbot_policy.artifacts import available_models, resolve_downloaded
from catbot_policy.configuration import POLICY_DEFAULTS, POLICY_PARAMETERS
from catbot_policy.worker_launch import WorkerLaunchSpec
from catbot_sim.ground import GROUND_FILTER_DEFAULTS
from catbot_supervisor_orin.pi_launch_arguments import (
    PI_LAUNCH_ARGUMENT_NAMES,
    PI_LAUNCH_FILE_ARGUMENT_NAMES,
)

from catbot_description import resolve_mapping

# Policy always runs on the Orin; Pi-hosted policy scenarios were removed
# 2026-12-11. physical_orin still starts the Pi supervisor over SSH.
SCENARIOS = {
    "physical_orin": "hardware",
    "simulation_orin": "simulation",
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


SettingsValue = str | bool | int | float | list[float]


class LaunchActions(NamedTuple):
    """Dynamically imported launch classes used to build actions."""

    DeclareLaunchArgument: "type[DeclareLaunchArgument]"
    ExecuteProcess: "type[ExecuteProcess]"
    IncludeLaunchDescription: "type[IncludeLaunchDescription]"
    Node: "type[LaunchNode]"
    ParameterValue: "type[ParameterValue]"
    PythonLaunchDescriptionSource: "type[PythonLaunchDescriptionSource]"
    Shutdown: "type[Shutdown]"


def decode_setting(original: object, value: str) -> SettingsValue:
    """Preserve the YAML default's type when applying launch overrides."""
    if isinstance(original, str):
        return value
    parsed = yaml.safe_load(value)
    if isinstance(original, bool):
        if not isinstance(parsed, bool):
            raise TypeError("Boolean launch options must be true or false")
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


class ExpandedSettings(UserDict):
    """Resolve path templates once, including references to other defaults."""

    def __init__(self, raw: dict[str, str]) -> None:
        super().__init__()
        self.raw = raw
        self.active: set[str] = set()

    def __missing__(self, key: str) -> str:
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


def pi_launch_overrides(values: dict[str, SettingsValue]) -> dict[str, object]:
    """Explicit Pi launch overrides only; unset names keep Pi defaults."""
    overrides = {}
    for key, value in values.items():
        if not key.startswith("rpi_"):
            continue
        name = key.removeprefix("rpi_")
        if name not in PI_LAUNCH_ARGUMENT_NAMES:
            raise ValueError(f"Unknown Pi launch setting: {name}")
        if value in ("", None):
            continue
        if name in PI_LAUNCH_FILE_ARGUMENT_NAMES:
            if not isinstance(value, str):
                raise ValueError("Hardware configuration paths must be strings")
            overrides[name] = value
            continue
        try:
            number = float(cast("float", value))
        except (TypeError, ValueError) as error:
            raise ValueError(
                f"Pi launch setting {name} must be a finite number"
            ) from error
        if isinstance(value, bool) or not math.isfinite(number):
            raise ValueError(f"Pi launch setting {name} must be a finite number")
        overrides[name] = number
    return overrides


def _launch_defaults(share: Path) -> dict[str, SettingsValue]:
    defaults_path = Path(
        os.environ.get("CATBOT_LAUNCH_DEFAULTS", share / "config/scenarios.yaml")
    )
    defaults = {
        **yaml.safe_load((share / "config/orin_supervisor.yaml").read_text()),
        **yaml.safe_load(defaults_path.read_text(encoding="utf-8")),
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
    for key in defaults:
        if key.startswith("rpi_") and (
            key.removeprefix("rpi_") not in PI_LAUNCH_ARGUMENT_NAMES
        ):
            raise ValueError(f"Unknown Pi launch setting: {key.removeprefix('rpi_')}")
    for name in PI_LAUNCH_ARGUMENT_NAMES:
        defaults.setdefault("rpi_" + name, "")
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
    return defaults


def _declarations(
    launch: LaunchActions, defaults: dict[str, SettingsValue], default_scenario: str
) -> list["DeclareLaunchArgument"]:
    declarations = [
        launch.DeclareLaunchArgument(
            "scenario", default_value=default_scenario, choices=list(SCENARIOS)
        )
    ]
    for key, value in defaults.items():
        encoded = (
            yaml.safe_dump(value, default_flow_style=True).split("\n...")[0].strip()
            if not isinstance(value, str)
            else value
        )
        declarations.append(
            launch.DeclareLaunchArgument(
                key,
                default_value=encoded,
                description=(
                    "Pi launch override; unset uses the Pi default "
                    "(ros2 launch catbot_supervisor_pi rpi.launch.py --show-args)"
                    if key.startswith("rpi_")
                    else None
                ),
            )
        )

    return declarations


def _resolve_camera(values: dict[str, SettingsValue], backend: str) -> bool:
    camera = values["enable_camera"]
    if isinstance(camera, bool):
        pass
    elif camera == "auto":
        camera = backend == "hardware"
    elif isinstance(camera, str) and camera.lower() in ("true", "false"):
        camera = camera.lower() == "true"
    else:
        raise ValueError("enable_camera must be auto, true or false")
    return bool(camera)


def _resolve_scenario_values(
    values: dict[str, SettingsValue], share: Path, backend: str
) -> tuple[dict[str, object] | None, bool]:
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
            json_string(values["mapping_file"], "mapping_file"),
            json_string(values["robot_profile"], "robot_profile"),
            json_string(values["robot_calibration"], "robot_calibration"),
            json_string(values["robot_description"], "robot_description"),
        )
    if description:
        values["robot_description"] = json.dumps(description)
        values["robot_profile"] = values["robot_calibration"] = ""
    if values["run_id"] or values["checkpoint"]:
        selected = resolve_downloaded(
            Path(str(values["policy_artifacts_directory"])),
            str(values["run_id"]),
            str(values["checkpoint"]),
            entity=str(values["policy_entity"]),
            project=str(values["policy_project"]),
        )
        values["run_directory"] = str(selected)
        values["policy_bundle"] = str(selected / "bundle")
        source = json.loads((selected / "bundle/source.json").read_text())
        values["run_id"] = source["run"]
        values["checkpoint"] = source["checkpoint"]
    if not (Path(str(values["run_directory"])).expanduser() / "config.json").is_file():
        raise ValueError(
            f"Missing downloaded run: {values['run_directory']}\n"
            + available_models(Path(str(values["policy_artifacts_directory"])))
        )
    for key in (
        "policy_bundle",
        "mapping_file",
        "run_directory",
        "rollout_repository",
        "policy_worker_project",
    ):
        if values[key]:
            values[key] = str(Path(str(values[key])).expanduser())
    if values["camera_calibration_file"]:
        load_calibration = importlib.import_module(
            "catbot_sim.camera_calibration"
        ).load_calibration

        calibration = load_calibration(
            str(values["camera_calibration_file"]),
            (Path(str(values["run_directory"])) / "model.xml").read_text(),
        )
        values["body_from_camera_wxyz"] = calibration["body_from_camera_wxyz"]
        values["body_to_camera_xyz"] = calibration["body_to_camera_xyz"]
        if description:
            cast("dict[str, object]", description["sensors"]).update(calibration)
    if description:
        values.update(cast("dict[str, SettingsValue]", description["sensors"]))
        values["robot_description"] = json.dumps(description)
    for device, project, environment, sync in (
        ("device", "rollout_repository", "worker_environment", "worker_sync"),
        (
            "policy_device",
            "policy_worker_project",
            "policy_worker_environment",
            "policy_worker_sync",
        ),
    ):
        resolved_environment, resolved_sync = worker_environment_options(
            str(values[device]),
            str(values[project]),
            str(values[environment]),
            cast("bool | str", values[sync]),
        )
        values[environment] = resolved_environment
        values[sync] = resolved_sync
        if sync != "worker_sync":
            # Policy nodes accept auto/true/false strings in every launch path.
            values[sync] = str(values[sync]).lower()
    camera = _resolve_camera(values, backend)
    return description, camera


@dataclass(frozen=True)
class _ScenarioContext:
    launch: LaunchActions
    share: Path
    name: str
    backend: str
    values: dict[str, SettingsValue]
    description: dict[str, object] | None
    camera: bool


def _scenario_actions(ctx: _ScenarioContext) -> list[object]:
    launch = ctx.launch
    share = ctx.share
    name = ctx.name
    backend = ctx.backend
    values = ctx.values
    description = ctx.description
    camera = ctx.camera
    actions = [
        launch.IncludeLaunchDescription(
            launch.PythonLaunchDescriptionSource(str(share / "launch/main.launch.py")),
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
                "diagnostics_stream_timeout": str(values["diagnostics_stream_timeout"]),
                "diagnostics_frame_timeout": str(values["diagnostics_frame_timeout"]),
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
            launch.Node(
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
                        "robot_description": launch.ParameterValue(
                            values["robot_description"], value_type=str
                        ),
                    }
                ],
            )
        )
    actions.append(
        launch.Node(
            package="catbot_sim",
            executable="bridge",
            output="screen",
            on_exit=launch.Shutdown(),
            parameters=[
                {
                    "backend": backend,
                    "managed_policy": backend == "simulation",
                    **{key: values[key] for key in BRIDGE_KEYS if key in values},
                    "robot_description": launch.ParameterValue(
                        values["robot_description"], value_type=str
                    ),
                }
            ],
        )
    )
    policy_parameters: dict[str, object] = {
        **{key: values[key] for key in POLICY_PARAMETERS if key != "simulation_mode"},
        "simulation_mode": backend == "simulation",
        "policy_python": launch.ParameterValue(values["policy_python"], value_type=str),
        "policy_worker_environment": launch.ParameterValue(
            values["policy_worker_environment"], value_type=str
        ),
        "policy_worker_sync": launch.ParameterValue(
            values["policy_worker_sync"], value_type=str
        ),
    }
    policy_parameters.update(
        robot_description=launch.ParameterValue(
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
        launch.Node(
            package="catbot_supervisor_orin" if backend == "hardware" else "catbot_sim",
            executable="orin" if backend == "hardware" else "supervisor",
            prefix=shlex.quote(str(values["policy_ros_python"])),
            output="screen",
            on_exit=launch.Shutdown(),
            parameters=[policy_parameters],
        )
    )
    if values["start_pi"] and name == "physical_orin":
        if not description and not values["remote_mapping_file"]:
            raise ValueError(
                "Legacy mapping_file with start_pi requires "
                "remote_mapping_file on the Pi"
            )
        actions.append(
            launch.ExecuteProcess(
                output="screen",
                on_exit=launch.Shutdown(),
                cmd=[
                    "ros2",
                    "run",
                    "catbot_sim",
                    "remote",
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
                    json.dumps(pi_launch_overrides(values)),
                ],
            )
        )
    return actions


def build_launch(default_scenario: str = "physical_orin") -> "LaunchDescription":
    get_package_share_directory = importlib.import_module(
        "ament_index_python.packages"
    ).get_package_share_directory
    launch_description = cast(
        "type[LaunchDescription]", importlib.import_module("launch").LaunchDescription
    )
    declare_launch_argument = cast(
        "type[DeclareLaunchArgument]",
        importlib.import_module("launch.actions").DeclareLaunchArgument,
    )
    execute_process = cast(
        "type[ExecuteProcess]", importlib.import_module("launch.actions").ExecuteProcess
    )
    include_launch_description = cast(
        "type[IncludeLaunchDescription]",
        importlib.import_module("launch.actions").IncludeLaunchDescription,
    )
    opaque_function = cast(
        "type[OpaqueFunction]", importlib.import_module("launch.actions").OpaqueFunction
    )
    shutdown = cast(
        "type[Shutdown]", importlib.import_module("launch.actions").Shutdown
    )
    python_launch_description_source = cast(
        "type[PythonLaunchDescriptionSource]",
        importlib.import_module(
            "launch.launch_description_sources"
        ).PythonLaunchDescriptionSource,
    )
    launch_configuration = cast(
        "type[LaunchConfiguration]",
        importlib.import_module("launch.substitutions").LaunchConfiguration,
    )
    node = cast("type[LaunchNode]", importlib.import_module("launch_ros.actions").Node)
    parameter_value = cast(
        "type[ParameterValue]",
        importlib.import_module("launch_ros.parameter_descriptions").ParameterValue,
    )

    share = Path(get_package_share_directory("catbot_launcher"))
    defaults = _launch_defaults(share)
    launch = LaunchActions(
        DeclareLaunchArgument=declare_launch_argument,
        ExecuteProcess=execute_process,
        IncludeLaunchDescription=include_launch_description,
        Node=node,
        ParameterValue=parameter_value,
        PythonLaunchDescriptionSource=python_launch_description_source,
        Shutdown=shutdown,
    )
    declarations = _declarations(launch, defaults, default_scenario)

    def start(context: object) -> list[object]:
        name = launch_configuration("scenario").perform(context)
        backend = SCENARIOS[name]
        raw = {key: launch_configuration(key).perform(context) for key in defaults}
        expanded = ExpandedSettings(raw)
        values: dict[str, SettingsValue] = {}
        for key, original in defaults.items():
            value = expanded[key]
            values[key] = decode_setting(original, value)
        description, camera = _resolve_scenario_values(values, share, backend)
        return _scenario_actions(
            _ScenarioContext(launch, share, name, backend, values, description, camera)
        )

    return launch_description([*declarations, opaque_function(function=start)])
