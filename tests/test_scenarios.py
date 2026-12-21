import importlib
import json
from pathlib import Path

import pytest
from catbot_launcher.scenarios import (
    ExpandedSettings,
    decode_setting,
    worker_environment_options,
)
from hypothesis import given
from hypothesis import strategies as st

PROJECT_ROOT_DIR = Path(__file__).resolve().parents[1]


@pytest.mark.parametrize(
    ("original", "text", "expected"),
    [
        ("x", "true", "true"),
        (True, "false", False),
        (1, "12", 12),
        (1.0, "2.5", 2.5),
        ([0.0, 0.0], "[1, 2]", [1.0, 2.0]),
    ],
)
def test_decode(original, text, expected):
    result = decode_setting(original, text)
    assert result == expected
    assert type(result) is type(expected)


@pytest.mark.parametrize(
    ("original", "text", "error"),
    [
        (True, "1", TypeError),
        ([0], "1", ValueError),
        ([0], "[]", ValueError),
        (1, "1.5", ValueError),
        (None, "0", ValueError),
        (1.0, "true", ValueError),
        (1, ".inf", ValueError),
        ([0], "[.nan]", ValueError),
    ],
)
def test_invalid_decode(original, text, error):
    with pytest.raises(error, match=r"launch options|launch default"):
        decode_setting(original, text)


@pytest.mark.parametrize(
    ("device", "env", "sync", "expected"),
    [
        ("cpu", "auto", "auto", ("", True)),
        ("cuda:0", "auto", "auto", ("/worker/.venv-cuda", False)),
        ("cuda", "/custom", "true", ("/custom", True)),
        ("cpu", "", "false", ("", False)),
    ],
)
def test_worker_options(device, env, sync, expected):
    assert worker_environment_options(device, "/worker", env, sync) == expected


@pytest.mark.parametrize("sync", ["invalid", 0, None])
def test_invalid_worker_options(sync):
    with pytest.raises(ValueError, match="Worker sync options"):
        worker_environment_options("cpu", "/worker", "", sync)


def test_expansion_is_recursive_and_cached():
    settings = ExpandedSettings(
        {"root": "/srv/root", "bundle": "{root}/bundle", "file": "{bundle}/policy"}
    )
    assert settings["file"] == "/srv/root/bundle/policy"
    settings.raw["root"] = "/changed"
    assert settings["root"] == "/srv/root"


def test_resolved_profile_json_is_not_a_launch_path_template():
    encoded = '{"schema_version": 1, "name": "{literal robot name}"}'
    assert (
        ExpandedSettings({"robot_description": encoded})["robot_description"] == encoded
    )


@pytest.mark.parametrize(
    "raw", [{"a": "{a}"}, {"a": "{b}", "b": "{a}"}, {"a": "{missing}"}]
)
def test_cycle_and_unknown_template(raw):
    settings = ExpandedSettings(raw)
    with pytest.raises(ValueError, match="Unknown or cyclic"):
        settings["a"]
    assert not settings.active


@given(
    st.sampled_from([0, 0.0, [0.0]]),
    st.sampled_from(["true", "false", ".nan", ".inf", "-.inf", "null"]),
)
def test_numeric_settings_never_accept_invalid_scalars(original, invalid):
    with pytest.raises(
        ValueError,
        match=r"Numeric launch options|Array launch options|Integer launch options",
    ):
        decode_setting(
            original, "[" + invalid + "]" if isinstance(original, list) else invalid
        )


@given(st.integers(min_value=-100000, max_value=100000))
def test_integer_roundtrip(value):
    assert decode_setting(0, str(value)) == value


@given(st.lists(st.integers(-100, 100), max_size=12).filter(lambda v: len(v) != 4))
def test_array_length_cannot_change(values):
    json = importlib.import_module("json")

    with pytest.raises(ValueError, match="Array launch options"):
        decode_setting([0.0] * 4, json.dumps(values))


@pytest.mark.parametrize(
    ("scenario", "camera", "monitor_camera", "motors", "start_pi"),
    [
        ("simulation_orin", "auto", "false", "false", False),
        ("simulation_orin", "auto", "false", "false", True),
        ("physical_orin", "auto", "true", "true", True),
        ("physical_orin", "auto", "true", "true", False),
        ("physical_orin", "false", "true", "true", False),
        ("simulation_orin", "true", "true", "false", False),
    ],
)
@pytest.mark.parametrize("saved_mount", [False, True])
@pytest.mark.parametrize("use_profile", [False, True])
def test_launch_applies_overrides_and_routes_workers(
    monkeypatch,
    tmp_path,
    scenario,
    camera,
    monitor_camera,
    motors,
    start_pi,
    saved_mount,
    use_profile,
):
    """Execute launch assembly using controlled YAML and CLI overrides."""
    sys = importlib.import_module("sys")
    module_type = importlib.import_module("types").ModuleType
    simple_namespace = importlib.import_module("types").SimpleNamespace
    mock = importlib.import_module("unittest.mock").Mock

    build_launch = importlib.import_module("catbot_launcher.scenarios").build_launch

    share = PROJECT_ROOT_DIR / "src/catbot_launcher"
    declarations, opaque, description = mock(), mock(), mock()
    modules = {
        "ament_index_python.packages": {
            "get_package_share_directory": mock(return_value=str(share))
        },
        "launch": {"LaunchDescription": description},
        "launch.actions": {
            "DeclareLaunchArgument": declarations,
            "OpaqueFunction": opaque,
            "ExecuteProcess": mock(),
            "IncludeLaunchDescription": mock(),
            "Shutdown": mock(),
        },
        "launch.launch_description_sources": {"PythonLaunchDescriptionSource": mock()},
        "launch.substitutions": {"LaunchConfiguration": mock()},
        "launch_ros.actions": {"Node": mock()},
        "launch_ros.parameter_descriptions": {
            "ParameterValue": mock(side_effect=lambda value, value_type: value)
        },
    }
    for name, members in modules.items():
        module = module_type(name)
        module.__dict__.update(members)
        monkeypatch.setitem(sys.modules, name, module)
    monkeypatch.setenv(
        "CATBOT_LAUNCH_DEFAULTS",
        str(PROJECT_ROOT_DIR / "tests/fixtures/launch_defaults.yaml"),
    )
    assert build_launch(scenario) is description.return_value
    defaults = {
        call.args[0]: call.kwargs["default_value"]
        for call in declarations.call_args_list[1:]
    }
    # Pi overrides declare unset; Pi defaults are not vendored here.
    assert len(defaults["rpi_heartbeat_timeout_seconds"]) == 0
    assert len(defaults["rpi_encoder_timeout_seconds"]) == 0
    # Execute the deferred callback, checking the wiring in every scenario.
    (tmp_path / "config.json").write_text("{}")
    raw = {
        **defaults,
        "scenario": scenario,
        "run_directory": str(tmp_path),
        "enable_camera": camera,
        "start_pi": str(start_pi).lower(),
        "rpi_heartbeat_timeout_seconds": "0.85",
        "rpi_encoder_timeout_seconds": "0.45",
        "imu_topic": "/custom/imu",
        "odom_topic": "/custom/odom",
        "worker_timeout": "7.5",
        "policy_startup_timeout": "17.5",
        "body_to_camera_xyz": "[0.4, -0.2, 0.1]",
        "estimate_contacts": "true",
        "enable_camera_calibration": str(start_pi).lower(),
    }
    expected_xyz = [0.4, -0.2, 0.1]
    profile = None
    if use_profile:
        profile_values = importlib.import_module("mapping_fixture").profile_values

        load_profile = importlib.import_module("catbot_description").load_profile

        profile = load_profile(profile_values())
        profile["sensors"]["body_to_camera_xyz"] = expected_xyz
        raw.update(mapping_file="", robot_description=json.dumps(profile))
    if saved_mount:
        save_calibration = importlib.import_module(
            "catbot_sim.camera_calibration"
        ).save_calibration

        xml = "<mujoco/>"
        (tmp_path / "model.xml").write_text(xml)
        expected_xyz = [0.35, 0.02, 0.07]
        calibration = tmp_path / "camera.json"
        save_calibration(
            calibration,
            {
                "body_from_camera_wxyz": [1, 0, 0, 0],
                "body_to_camera_xyz": expected_xyz,
            },
            xml,
        )
        raw["camera_calibration_file"] = str(calibration)
    modules["launch.substitutions"]["LaunchConfiguration"].side_effect = lambda key: (
        simple_namespace(perform=lambda context: raw[key])
    )
    opaque.call_args.kwargs["function"](None)
    call = modules["launch.actions"]["IncludeLaunchDescription"].call_args
    arguments = dict(call.kwargs["launch_arguments"])
    assert arguments["enable_diagnostics"] == "false"
    assert arguments["enable_foxglove"] == "false"
    assert arguments["monitor_camera"] == monitor_camera
    assert arguments["monitor_motors"] == motors
    assert arguments["monitor_odometry"] == motors
    assert arguments["monitor_robot"] == "true"
    assert arguments["imu_topic"] == "/custom/imu"
    assert arguments["odom_topic"] == "/custom/odom"
    nodes = {
        call.kwargs["package"]: call.kwargs
        for call in modules["launch_ros.actions"]["Node"].call_args_list
    }
    bridge = next(
        call.kwargs["parameters"][0]
        for call in modules["launch_ros.actions"]["Node"].call_args_list
        if call.kwargs["executable"] == "bridge"
    )
    assert bridge["backend"] == (
        "hardware" if scenario.startswith("physical") else "simulation"
    )
    assert bridge["worker_timeout"] == pytest.approx(7.5, rel=0, abs=0)
    assert bridge["command_timeout_seconds"] == pytest.approx(0.9, rel=0, abs=0)
    assert bridge["camera_ground_height"] == pytest.approx(0.28, rel=0, abs=0)
    assert bridge["camera_height_frame"] == "front_center"
    assert bridge["body_to_camera_xyz"] == expected_xyz
    assert bridge["estimate_contacts"] is True
    assert bridge["mapping_file"] == (
        "" if use_profile else "/test workspace/mapping.json"
    )
    if profile:
        resolved = json.loads(bridge["robot_description"])
        assert resolved["sensors"]["body_to_camera_xyz"] == expected_xyz
    calibrators = [
        call.kwargs
        for call in modules["launch_ros.actions"]["Node"].call_args_list
        if call.kwargs["executable"] == "camera_calibration"
    ]
    assert bool(calibrators) is (scenario == "physical_orin" and start_pi)
    if calibrators:
        parameters = calibrators[0]["parameters"][0]
        assert parameters["body_to_camera_xyz"] == expected_xyz
        assert parameters["run_directory"] == str(tmp_path)
        assert parameters["imu_topic"] == "/custom/imu"
    if scenario == "physical_orin":
        assert "catbot_policy" not in nodes
        owner = nodes["catbot_supervisor_orin"]
        assert owner["executable"] == "orin"
    else:
        assert "catbot_supervisor_orin" not in nodes
        owner = nodes["catbot_sim"]
        assert owner["executable"] == "supervisor"
    assert owner["prefix"] == "/test/python3"
    policy = owner["parameters"][0]
    assert policy["policy_bundle"] == "/test workspace/bundle"
    assert policy["feedback_timeout"] == pytest.approx(0.6, rel=0, abs=0)
    assert policy["policy_startup_timeout"] == pytest.approx(17.5, rel=0, abs=0)
    # The policy command timeout comes from policy_command_timeout,
    # not the bridge's shared command_timeout setting (0.4 here).
    assert policy["command_timeout"] == pytest.approx(0.7, rel=0, abs=0)
    assert policy["simulation_mode"] is scenario.startswith("simulation")
    assert policy["scenario"] == scenario
    if scenario == "physical_orin":
        assert "supervised_actions" not in policy
    else:
        assert policy["action_timeout"] == pytest.approx(0.4, rel=0, abs=0)
        assert bridge["managed_policy"] is True
    processes = modules["launch.actions"]["ExecuteProcess"].call_args_list
    if scenario == "physical_orin" and start_pi:
        assert len(processes) == 1
        command = processes[0].kwargs["cmd"]
        options = dict(zip(command[4::2], command[5::2], strict=True))
        rpi_arguments = json.loads(options.pop("--rpi-launch-arguments"))
        # Only explicit overrides forward; unset names keep Pi defaults.
        assert rpi_arguments == {
            "heartbeat_timeout_seconds": 0.85,
            "encoder_timeout_seconds": 0.45,
        }
        assert options == {
            "--host": "test-pi.local",
            "--user": "test-user",
            "--workspace": "/remote workspace",
            "--environment": "/remote environment.bash",
            "--ros-overlay": "/remote overlay/setup.bash",
            "--network-interface": "test-eth",
            "--mapping-file": "" if use_profile else "/remote workspace/mapping.json",
            "--robot-description": bridge["robot_description"] if use_profile else "",
        }
    else:
        assert not processes


def test_json_job_configuration_is_literal_not_a_path_template():
    raw = '{"eval": ["python", "-c", "print({})"]}'
    settings = ExpandedSettings({"supervisor_offline_jobs_json": raw})
    assert settings["supervisor_offline_jobs_json"] == raw
