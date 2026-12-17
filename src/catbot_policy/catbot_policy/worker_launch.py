"""Shared uv worker launch configuration; safe to import on ROS Python."""

import os
from dataclasses import dataclass
from pathlib import Path

import catbot_description


@dataclass(frozen=True)
class WorkerLaunchOptions:
    device: str = "cpu"
    environment: str = ""
    sync: bool | str = True
    python: str | None = None


@dataclass(frozen=True)
class WorkerLaunchSpec:
    command: list
    environment: dict

    @staticmethod
    def resolve(
        device: str, project: object, environment: str, sync: bool | str
    ) -> tuple:
        """Resolve defaults without inspecting possibly remote filesystem paths."""
        cuda = str(device).startswith("cuda")
        if environment == "auto":
            environment = str(Path(project) / ".venv-cuda") if cuda else ""
        if sync == "auto":
            sync = not cuda
        elif isinstance(sync, str) and sync.lower() in ("true", "false"):
            sync = sync.lower() == "true"
        elif not isinstance(sync, bool):
            msg = "Worker sync options must be auto, true or false"
            raise ValueError(msg)
        return environment, sync

    @classmethod
    def build(
        cls,
        project: object,
        uv: object,
        arguments: list,
        options: WorkerLaunchOptions | None = None,
    ) -> "WorkerLaunchSpec":
        options = options or WorkerLaunchOptions()
        device, python = options.device, options.python
        project = Path(project).expanduser().resolve()
        environment, sync = cls.resolve(
            device, project, options.environment, options.sync
        )
        env = os.environ.copy()
        for name in (
            "PYTHONPATH",
            "PYTHONHOME",
            "VIRTUAL_ENV",
            "UV_PROJECT_ENVIRONMENT",
        ):
            env.pop(name, None)
        # Only the stdlib description package crosses the ROS/worker boundary.
        env["CATBOT_DESCRIPTION_PACKAGE_ROOT"] = str(
            Path(catbot_description.__file__).resolve().parent.parent
        )
        if environment:
            selected = Path(environment).expanduser().resolve()
            if not sync and not (selected / "bin/python").is_file():
                msg = (
                    f"Prepare the worker environment at {selected} first, or select "
                    "CPU. "
                    "Jetson CUDA needs a matching PyTorch build."
                )
                raise ValueError(msg)
            env["UV_PROJECT_ENVIRONMENT"] = str(selected)
        command = [
            uv,
            "run",
            "--locked" if sync else "--no-sync",
            "--project",
            str(project),
        ]
        if python:
            command += ["--python", python]
        command += ["python", *arguments, "--device", device]
        return cls(command, env)
