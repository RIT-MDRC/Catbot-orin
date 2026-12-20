"""Enforce argv execution and executable selection at the runtime boundary."""

import importlib
import json
import os
import sys
from pathlib import Path
from unittest.mock import Mock

import pytest

from catbot_supervisor_orin import process


@pytest.mark.parametrize("launch", [process.run_process, process.start_process])
@pytest.mark.parametrize(
    ("command", "options"),
    [
        ("echo unsafe", {}),
        ([], {}),
        ([""], {}),
        (["echo", 1], {}),
        (["echo", "bad\0arg"], {}),
        (["echo"], {"shell": True}),
        (["echo"], {"shell": "yes"}),
        (["echo"], {"executable": "/bin/sh"}),
    ],
)
def test_invalid_execution_never_spawns(monkeypatch, launch, command, options):
    spawn = Mock()
    monkeypatch.setattr(process.subprocess, "Popen", spawn)
    with pytest.raises((TypeError, ValueError)):
        launch(command, **options)
    spawn.assert_not_called()


def test_resolution_uses_child_environment_and_preserves_arguments(tmp_path):
    tool = tmp_path / "probe"
    tool.write_text("#!/bin/sh\nprintf '%s\\n' \"$@\"\n")
    tool.chmod(0o755)
    result = process.run_process(
        ["probe", "two words", "$(false); *", ""],
        env={"PATH": str(tmp_path)},
        capture_output=True,
        text=True,
        check=True,
    )
    assert result.args[0] == str(tool)
    assert result.stdout.splitlines() == ["two words", "$(false); *", ""]


def test_relative_executable_uses_child_working_directory(tmp_path):
    tool = tmp_path / "probe"
    tool.write_text("#!/bin/sh\nexit 23\n")
    tool.chmod(0o755)
    child = process.start_process(["./probe"], cwd=tmp_path)
    assert child.wait(timeout=5) == 23


def test_missing_executable_fails_before_spawn(tmp_path):
    with pytest.raises(FileNotFoundError):
        process.start_process(["missing-catbot-tool"], env={"PATH": str(tmp_path)})


def test_offline_exec_receives_validated_command_and_limits(monkeypatch):
    offline_worker = importlib.import_module("catbot_supervisor_orin.offline_worker")

    monkeypatch.setattr(
        sys, "argv", ["worker", "--cpu", "2", "--", sys.executable, "-c", "pass"]
    )
    events = []
    monkeypatch.setattr(
        offline_worker.os, "nice", lambda value: events.append(("nice", value))
    )
    monkeypatch.setattr(
        offline_worker.os,
        "sched_setaffinity",
        lambda pid, cpus: events.append(("affinity", cpus)),
        raising=False,
    )
    monkeypatch.setattr(
        offline_worker.resource,
        "setrlimit",
        lambda kind, limits: events.append((kind, limits)),
    )
    run = Mock(return_value=Mock(returncode=0))
    monkeypatch.setattr(offline_worker, "run_process", run)
    with pytest.raises(SystemExit) as exit_info:
        offline_worker.main()
    assert exit_info.value.code == 0
    argv = run.call_args.args[0]
    assert Path(argv[0]).is_absolute()
    assert argv[1:] == ["-c", "pass"]
    assert run.call_args.kwargs["env"] == dict(os.environ)
    assert events == [
        ("nice", 15),
        ("affinity", {2}),
        (offline_worker.resource.RLIMIT_AS, (2048 * 1024 * 1024,) * 2),
        (offline_worker.resource.RLIMIT_CPU, (600, 600)),
    ]


@pytest.mark.skipif(sys.platform != "linux", reason="Linux resource envelope")
def test_offline_exec_preserves_group_and_resource_limits():
    env = dict(os.environ)
    env["PYTHONPATH"] = str(Path(process.__file__).resolve().parents[1])
    code = (
        "import json, os, resource; "
        "print(json.dumps([os.getpid(), os.getpgrp(), os.nice(0), "
        "resource.getrlimit(resource.RLIMIT_CPU), "
        "resource.getrlimit(resource.RLIMIT_AS)]))"
    )
    child = process.start_process(
        [
            sys.executable,
            "-m",
            "catbot_supervisor_orin.offline_worker",
            "--cpu-seconds",
            "9",
            "--memory-mib",
            "512",
            "--",
            sys.executable,
            "-c",
            code,
        ],
        env=env,
        stdout=process.subprocess.PIPE,
        stderr=process.subprocess.PIPE,
        text=True,
        start_new_session=True,
    )
    stdout, stderr = child.communicate(timeout=10)
    assert child.returncode == 0, stderr
    pid, group, nice, cpu, memory = json.loads(stdout)
    assert group == child.pid
    assert pid != child.pid
    assert nice >= 15
    assert cpu == [9, 9]
    assert memory == [512 * 1024 * 1024] * 2
