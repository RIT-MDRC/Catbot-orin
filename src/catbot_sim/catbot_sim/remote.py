"""SSH supervisor with a stdin lease; remote process group dies on disconnect.

Starts only the Pi supervisor (Foundation + gate) for physical_orin.
Policy runs on the Orin; there is no Pi-hosted policy role anymore.
"""

import argparse
import json
import shlex
import signal
import subprocess
import threading
from pathlib import Path

from catbot_supervisor.rpi_configuration import RPI_DEFAULTS, validate_positive
from foundation.configuration import FOUNDATION_DEFAULTS

REMOTE = Path(__file__).with_name("remote_supervisor.py").read_text()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--mapping-file", default="")
    parser.add_argument("--robot-profile", default="")
    parser.add_argument("--robot-calibration", default="")
    parser.add_argument("--robot-description", default="")
    parser.add_argument("--host", default="192.168.0.3")
    parser.add_argument("--user", required=True)
    parser.add_argument("--workspace", required=True)
    parser.add_argument("--ros-overlay", default="")
    parser.add_argument("--network-interface", default="eth0")
    parser.add_argument(
        "--rpi-launch-arguments",
        default="{}",
        help="JSON object of Pi launch operational settings",
    )
    parser.add_argument(
        "--environment",
        default="/home/catbot/.config/catbot/ros_environment.bash",
    )
    args = parser.parse_args()
    from catbot_description import resolve_mapping

    description = None
    if (
        not args.mapping_file
        or args.robot_profile
        or args.robot_calibration
        or args.robot_description
    ):
        _, description = resolve_mapping(
            args.mapping_file,
            args.robot_profile,
            args.robot_calibration,
            args.robot_description,
        )
    if description:
        args.robot_description = json.dumps(description)
        args.robot_profile = args.robot_calibration = ""

    try:
        rpi_arguments = json.loads(args.rpi_launch_arguments)
        if not isinstance(rpi_arguments, dict) or set(rpi_arguments) - {
            *RPI_DEFAULTS,
            *FOUNDATION_DEFAULTS,
            "hardware_config_file",
            "protocol_config_file",
        }:
            raise ValueError("Unknown Pi launch setting")
        validate_positive(
            {
                key: value
                for key, value in rpi_arguments.items()
                if key not in ("hardware_config_file", "protocol_config_file")
            }
        )
        if any(
            not isinstance(rpi_arguments.get(key, ""), str)
            for key in ("hardware_config_file", "protocol_config_file")
        ):
            raise ValueError("Hardware configuration paths must be strings")
    except (ValueError, TypeError) as error:
        parser.error(str(error))
    if (
        args.host.startswith("-")
        or args.user.startswith("-")
        or any(c.isspace() for c in args.host + args.user)
    ):
        raise ValueError("Invalid SSH destination")
    quote = shlex.quote
    setup = [
        "source " + quote(args.environment),
        "source "
        + quote(args.ros_overlay or args.workspace.rstrip("/") + "/install/setup.bash"),
    ]
    command = shlex.join(
        [
            "ros2",
            "launch",
            "catbot_supervisor",
            "rpi.launch.py",
            "network_interface:=" + args.network_interface,
            *(["mapping_file:=" + args.mapping_file] if args.mapping_file else []),
            *(
                ["robot_description:=" + args.robot_description]
                if args.robot_description
                else []
            ),
            *[
                name + ":=" + str(value)
                for name, value in rpi_arguments.items()
                if value != ""
            ],
        ]
    )
    script = " && ".join([*setup, "exec " + command])
    remote_command = shlex.join(
        ["python3", "-u", "-c", REMOTE, json.dumps({"command": script})]
    )
    stop = threading.Event()
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: stop.set())
    child = subprocess.Popen(
        [
            "ssh",
            "-T",
            "-o",
            "BatchMode=yes",
            "-o",
            "ConnectTimeout=10",
            "-o",
            "ServerAliveInterval=3",
            "-o",
            "ServerAliveCountMax=3",
            args.user + "@" + args.host,
            remote_command,
        ],
        stdin=subprocess.PIPE,
    )
    stdin = child.stdin
    if stdin is None:
        raise RuntimeError("SSH lease pipe was not created")
    try:
        while child.poll() is None and not stop.wait(1):
            stdin.write(b"lease\n")
            stdin.flush()
    except BrokenPipeError:
        pass
    finally:
        try:
            stdin.close()
        except BrokenPipeError:
            pass
        try:
            child.wait(timeout=12)
        except subprocess.TimeoutExpired:
            child.terminate()
            try:
                child.wait(timeout=3)
            except subprocess.TimeoutExpired:
                child.kill()
                child.wait()
    if not stop.is_set() and child.returncode:
        raise SystemExit(child.returncode)
