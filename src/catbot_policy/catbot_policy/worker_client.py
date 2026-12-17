"""Bounded JSON-lines subprocess transport; stdlib only, compatible with ROS Python."""

import contextlib
import json
import os
import queue
import signal
import subprocess
import threading
from dataclasses import dataclass
from pathlib import Path

from catbot_policy.configuration import inference_python
from catbot_policy.protocol import MAX_LINE_BYTES, VERSION
from catbot_policy.worker_launch import WorkerLaunchOptions, WorkerLaunchSpec


@dataclass(frozen=True)
class WorkerClientConfig:
    project: object
    python: object
    uv: object
    bundle: object
    mapping: object
    feedback_timeout: float
    ack_timeout: float
    startup_timeout: float
    device: str = "cpu"
    environment: str = "auto"
    sync: bool | str = "auto"
    torch_compatibility: str = "auto"
    mapping_json: str = ""


def _worker_arguments(config: WorkerClientConfig, project: Path, runner: Path) -> tuple:
    """Build worker argv and resolve the launch environment and project."""
    arguments = [
        str(runner),
        "--bundle",
        config.bundle,
        "--feedback-timeout",
        str(config.feedback_timeout),
        "--ack-timeout",
        str(config.ack_timeout),
        "--torch-compatibility",
        config.torch_compatibility,
    ]
    if config.mapping:
        arguments += ["--mapping", config.mapping]
    if config.mapping_json:
        arguments += ["--mapping-json", config.mapping_json]
    environment, sync = WorkerLaunchSpec.resolve(
        config.device, project, config.environment, config.sync
    )
    if str(config.device).startswith("cuda"):
        if sync:
            msg = (
                "CUDA inference requires policy_worker_sync:=false (or auto); "
                "prepare the Jetson environment with inference/setup_environment.py"
            )
            raise ValueError(msg)
        # This project permits older Python without applying the CPU Torch lock.
        project = project / "cuda"
        if not (project / "pyproject.toml").is_file():
            msg = "policy_worker_project needs its cuda project directory"
            raise ValueError(msg)
    return arguments, project, environment, sync


class WorkerClient:
    def __init__(self, config: WorkerClientConfig) -> None:
        project = config.project
        python = config.python
        uv = config.uv
        startup_timeout = config.startup_timeout
        device = config.device
        project = Path(project).expanduser().resolve()
        runner = project / "run_worker.py"
        if not runner.is_file() or not (project / "uv.lock").is_file():
            msg = "policy_worker_project needs the initialized inference uv project"
            raise ValueError(msg)
        arguments, project, environment, sync = _worker_arguments(
            config, project, runner
        )
        spec = WorkerLaunchSpec.build(
            project,
            uv,
            arguments,
            WorkerLaunchOptions(
                device=device,
                environment=environment,
                sync=sync,
                python=inference_python(device, python),
            ),
        )
        self.closed = False
        self.events = queue.Queue(maxsize=8)
        self.process = subprocess.Popen(
            spec.command,
            stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,
            text=True,
            bufsize=1,
            start_new_session=True,
            env=spec.environment,
        )
        self.stdin, self.stdout = self.process.stdin, self.process.stdout
        if self.stdin is None or self.stdout is None:
            msg = "Failed to create policy protocol pipes"
            raise RuntimeError(msg)
        self.thread = threading.Thread(target=self._read, daemon=True)
        self.thread.start()
        try:
            self.ready = self.events.get(timeout=startup_timeout)
            self._require_ready()
        except queue.Empty as error:
            self.close()
            msg = "Policy worker initialization timed out"
            raise RuntimeError(msg) from error
        except BaseException:
            self.close()
            raise

    def _require_ready(self) -> None:
        if self.ready.get("type") != "ready":
            raise RuntimeError(self.ready.get("error", "Worker failed to initialize"))

    def _read_loop(self) -> None:
        if self.stdout is None:
            msg = "No worker stdout"
            raise RuntimeError(msg)
        while True:
            line = self.stdout.readline(MAX_LINE_BYTES + 1)
            if not line:
                msg = "Policy worker exited"
                raise RuntimeError(msg)
            if len(line.encode()) > MAX_LINE_BYTES or not line.endswith("\n"):
                msg = "Invalid or oversized worker response"
                raise ValueError(msg)
            value = json.loads(line)
            if not isinstance(value, dict) or value.get("version") != VERSION:
                msg = "Unsupported worker protocol"
                raise ValueError(msg)
            self.events.put_nowait(value)

    def _read(self) -> None:
        try:
            self._read_loop()
        except (OSError, ValueError, RuntimeError, queue.Full) as error:
            with contextlib.suppress(queue.Full):
                self.events.put_nowait({"type": "error", "error": str(error)})

    def send(self, message: dict) -> None:
        line = json.dumps({"version": VERSION, **message}, allow_nan=False) + "\n"
        if len(line.encode()) > MAX_LINE_BYTES:
            msg = "Policy request exceeds protocol limit"
            raise ValueError(msg)
        if self.stdin is None:
            msg = "No worker stdin"
            raise RuntimeError(msg)
        self.stdin.write(line)
        self.stdin.flush()

    def close(self) -> None:
        if self.closed:
            return
        self.closed = True
        for sig, timeout in ((signal.SIGTERM, 5), (signal.SIGKILL, 2)):
            with contextlib.suppress(ProcessLookupError):
                os.killpg(self.process.pid, sig)
            try:
                self.process.wait(timeout=timeout)
                break
            except subprocess.TimeoutExpired:
                continue
        # uv may exit before its child; reap any remaining group members too.
        with contextlib.suppress(ProcessLookupError):
            os.killpg(self.process.pid, signal.SIGKILL)
        self.thread.join(timeout=1)
        if self.stdin is not None:
            with contextlib.suppress(BrokenPipeError):
                self.stdin.close()
        if self.stdout is not None:
            self.stdout.close()
