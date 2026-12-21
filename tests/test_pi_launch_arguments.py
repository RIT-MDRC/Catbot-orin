"""Pi defaults live on the Pi; Orin forwards explicit overrides only."""

import ast
import importlib
from pathlib import Path

import pytest
from catbot_launcher.scenarios import pi_launch_overrides
from catbot_supervisor_orin.pi_launch_arguments import (
    PI_LAUNCH_ARGUMENT_NAMES,
    PI_LAUNCH_FILE_ARGUMENT_NAMES,
)

PROJECT_ROOT_DIR = Path(__file__).resolve().parents[1]


def test_no_vendored_pi_defaults_module_or_imports():
    assert not (
        PROJECT_ROOT_DIR
        / "src/catbot_supervisor_orin/catbot_supervisor_orin/pi_defaults.py"
    ).exists()
    for path in [
        *PROJECT_ROOT_DIR.glob("src/*/catbot_*/**/*.py"),
        *PROJECT_ROOT_DIR.glob("src/*/launch/*.py"),
        PROJECT_ROOT_DIR / "AGENTS.md",
        *PROJECT_ROOT_DIR.glob("docs/*.md"),
    ]:
        if "build" in path.parts:
            continue
        assert "pi_defaults" not in path.read_text(), path


def test_name_contract_has_no_duplicates_or_removed_gain_settings():
    assert len(set(PI_LAUNCH_ARGUMENT_NAMES)) == len(PI_LAUNCH_ARGUMENT_NAMES)
    assert set(PI_LAUNCH_FILE_ARGUMENT_NAMES) <= set(PI_LAUNCH_ARGUMENT_NAMES)
    assert "gain_scale_step" not in PI_LAUNCH_ARGUMENT_NAMES
    assert "gain_update_period_seconds" not in PI_LAUNCH_ARGUMENT_NAMES


@pytest.mark.skipif(
    not (PROJECT_ROOT_DIR / "external/Catbot/src/catbot_supervisor_pi").is_dir(),
    reason="test-only Catbot checkout absent",
)
def test_name_contract_matches_pi_launch_argument_names():
    rpi_defaults = importlib.import_module(
        "catbot_supervisor_pi.rpi_configuration"
    ).RPI_DEFAULTS
    foundation_defaults = importlib.import_module(
        "foundation.configuration"
    ).FOUNDATION_DEFAULTS

    owner_names = {
        *rpi_defaults,
        *foundation_defaults,
        "hardware_config_file",
        "protocol_config_file",
    }
    assert set(PI_LAUNCH_ARGUMENT_NAMES) == owner_names


def test_unset_overrides_forward_nothing():
    values = {"rpi_" + name: "" for name in PI_LAUNCH_ARGUMENT_NAMES}
    values["remote_host"] = "test-pi.local"
    assert pi_launch_overrides(values) == {}


def test_explicit_overrides_forward_unchanged():
    assert pi_launch_overrides(
        {
            "rpi_heartbeat_timeout_seconds": "0.85",
            "rpi_encoder_timeout_seconds": 0.45,
            "rpi_hardware_config_file": "/remote/pinconfig.json",
            "rpi_protocol_config_file": "",
        }
    ) == {
        "heartbeat_timeout_seconds": 0.85,
        "encoder_timeout_seconds": 0.45,
        "hardware_config_file": "/remote/pinconfig.json",
    }


@pytest.mark.parametrize(
    "values",
    [
        {"rpi_unknown_setting": "1"},
        {"rpi_gain_scale_step": "0.05"},
        {"rpi_heartbeat_timeout_seconds": "soon"},
        {"rpi_heartbeat_timeout_seconds": True},
        {"rpi_heartbeat_timeout_seconds": float("nan")},
        {"rpi_hardware_config_file": 3},
    ],
)
def test_invalid_overrides_are_rejected(values):
    with pytest.raises(
        ValueError, match=r"Pi launch setting|Hardware configuration paths"
    ):
        pi_launch_overrides(values)


def test_standalone_launch_declares_unset_overrides_only():
    source = (
        PROJECT_ROOT_DIR / "src/catbot_policy/launch/catbot.launch.py"
    ).read_text()
    tree = ast.parse(source)
    assert "PI_LAUNCH_ARGUMENT_NAMES" in source
    assert "RPI_DEFAULTS" not in source
    assert "FOUNDATION_DEFAULTS" not in source
    # Every Pi override declaration defaults to unset (""); the Pi
    # gateway include is built by _pi_gateway from set values only.
    declarations = [
        node
        for node in ast.walk(tree)
        if isinstance(node, ast.Call)
        and getattr(node.func, "id", "") == "DeclareLaunchArgument"
        and any(keyword.arg == "description" for keyword in node.keywords)
    ]
    assert declarations
    for declaration in declarations:
        default = next(
            keyword.value
            for keyword in declaration.keywords
            if keyword.arg == "default_value"
        )
        assert isinstance(default, ast.Constant)
        assert len(default.value) == 0
