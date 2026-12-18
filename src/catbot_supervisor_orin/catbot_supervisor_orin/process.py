"""Validated, shell-free subprocess boundary for the Orin workspace."""

import os
import shutil
import subprocess
from collections.abc import Sequence


def resolve_executable(name, *, env=None, cwd=None):
    name = os.fspath(name)
    if os.path.dirname(name) and not os.path.isabs(name):
        name = os.path.abspath(os.path.join(cwd or os.curdir, name))
    search_path = [
        entry
        if os.path.isabs(entry)
        else os.path.abspath(os.path.join(cwd or os.curdir, entry))
        for entry in os.get_exec_path(env)
    ]
    path = shutil.which(name, path=os.pathsep.join(search_path))
    if path is None:
        raise FileNotFoundError(f"executable not found on PATH: {name}")
    return os.path.abspath(path)


def validated_command(command, options):
    if not isinstance(command, Sequence) or isinstance(command, (str, bytes)):
        raise TypeError("command must be a nonempty argv sequence")
    if not command or any(
        not isinstance(part, str) or "\0" in part for part in command
    ):
        raise ValueError("command must contain strings without NUL bytes")
    if not command[0]:
        raise ValueError("command executable must not be empty")
    if options.get("shell", False) is not False or "executable" in options:
        raise ValueError("shell execution and executable overrides are forbidden")
    return [
        resolve_executable(command[0], env=options.get("env"), cwd=options.get("cwd")),
        *command[1:],
    ]


def run_process(command, **kwargs):
    return subprocess.run(validated_command(command, kwargs), **kwargs)


def start_process(command, **kwargs):
    return subprocess.Popen(validated_command(command, kwargs), **kwargs)
