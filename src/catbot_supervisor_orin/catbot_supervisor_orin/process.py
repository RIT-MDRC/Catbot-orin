"""Validated, shell-free subprocess boundary for the Orin workspace."""

import os
import shutil
import subprocess
from collections.abc import Mapping, Sequence
from pathlib import Path


def _absolute(base: str | Path, path: str | Path) -> str:
    # Lexical normalization only: Path.resolve() would follow symlinks,
    # turning a venv python into the base interpreter and losing the venv.
    return os.path.normpath(Path(base, path).absolute())


def resolve_executable(
    name: str | Path,
    *,
    env: Mapping[str, str] | None = None,
    cwd: str | Path | None = None,
) -> str:
    name = os.fspath(name)
    base = cwd or Path.cwd()
    if os.sep in name and not Path(name).is_absolute():
        name = _absolute(base, name)
    search_path = [
        entry if Path(entry).is_absolute() else _absolute(base, entry)
        for entry in os.get_exec_path(env)
    ]
    path = shutil.which(name, path=os.pathsep.join(search_path))
    if path is None:
        raise FileNotFoundError(f"executable not found on PATH: {name}")
    return _absolute(Path.cwd(), path)


def validated_command(command: object, options: dict) -> list:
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


def run_process(command: object, **kwargs: object) -> subprocess.CompletedProcess:
    check = kwargs.pop("check", False)
    return subprocess.run(validated_command(command, kwargs), check=check, **kwargs)


def start_process(command: object, **kwargs: object) -> subprocess.Popen:
    return subprocess.Popen(validated_command(command, kwargs), **kwargs)
