"""Validated, shell-free subprocess boundary for the Orin workspace."""

from __future__ import annotations

import os
import shutil
import subprocess
from collections.abc import Callable, Mapping, Sequence
from pathlib import Path
from typing import IO, TYPE_CHECKING, Literal, TypedDict, cast, overload

if TYPE_CHECKING:
    from typing_extensions import Required, Unpack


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


def validated_command(command: object, options: Mapping[str, object]) -> list[str]:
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
        resolve_executable(
            command[0],
            env=cast("Mapping[str, str] | None", options.get("env")),
            cwd=cast("str | Path | None", options.get("cwd")),
        ),
        *cast("Sequence[str]", command)[1:],
    ]


_Run = Callable[
    ..., subprocess.CompletedProcess[str] | subprocess.CompletedProcess[bytes]
]


class _RunTextOptions(TypedDict, total=False):
    check: bool
    capture_output: bool
    text: Required[Literal[True]]
    input: str | None
    env: Mapping[str, str] | None
    cwd: str | Path | None
    timeout: float | None


class _RunBytesOptions(TypedDict, total=False):
    check: bool
    capture_output: bool
    text: Literal[False]
    input: bytes | None
    env: Mapping[str, str] | None
    cwd: str | Path | None
    timeout: float | None


@overload
def run_process(
    command: object, **kwargs: Unpack[_RunTextOptions]
) -> subprocess.CompletedProcess[str]: ...


@overload
def run_process(
    command: object, **kwargs: Unpack[_RunBytesOptions]
) -> subprocess.CompletedProcess[bytes]: ...


class _RunOptions(TypedDict, total=False):
    check: bool
    capture_output: bool
    text: bool
    input: str | bytes | None
    env: Mapping[str, str] | None
    cwd: str | Path | None
    timeout: float | None


def run_process(
    command: object, **kwargs: Unpack[_RunOptions]
) -> subprocess.CompletedProcess[str] | subprocess.CompletedProcess[bytes]:
    options = cast("dict[str, object]", kwargs)
    check = kwargs.pop("check", False)
    run = cast("_Run", subprocess.run)
    return run(validated_command(command, options), check=check, **kwargs)


class _StartTextOptions(TypedDict, total=False):
    stdin: int | IO[bytes] | IO[str] | None
    stdout: int | IO[bytes] | IO[str] | None
    stderr: int | IO[bytes] | IO[str] | None
    text: Required[Literal[True]]
    bufsize: int
    start_new_session: bool
    env: Mapping[str, str] | None
    cwd: str | Path | None


class _StartBytesOptions(TypedDict, total=False):
    stdin: int | IO[bytes] | IO[str] | None
    stdout: int | IO[bytes] | IO[str] | None
    stderr: int | IO[bytes] | IO[str] | None
    text: Literal[False]
    bufsize: int
    start_new_session: bool
    env: Mapping[str, str] | None
    cwd: str | Path | None


@overload
def start_process(
    command: object, **kwargs: Unpack[_StartTextOptions]
) -> subprocess.Popen[str]: ...


@overload
def start_process(
    command: object, **kwargs: Unpack[_StartBytesOptions]
) -> subprocess.Popen[bytes]: ...


class _StartOptions(TypedDict, total=False):
    stdin: int | IO[bytes] | IO[str] | None
    stdout: int | IO[bytes] | IO[str] | None
    stderr: int | IO[bytes] | IO[str] | None
    text: bool
    bufsize: int
    start_new_session: bool
    env: Mapping[str, str] | None
    cwd: str | Path | None


def start_process(
    command: object, **kwargs: Unpack[_StartOptions]
) -> subprocess.Popen[str] | subprocess.Popen[bytes]:
    options = cast("dict[str, object]", kwargs)
    return subprocess.Popen(validated_command(command, options), **kwargs)
