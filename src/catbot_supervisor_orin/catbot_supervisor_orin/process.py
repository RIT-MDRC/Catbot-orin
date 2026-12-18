"""Single subprocess boundary for the Orin workspace."""

import shutil
import subprocess


def resolve_executable(name):
    path = shutil.which(name)
    if path is None:
        raise FileNotFoundError(f"executable not found on PATH: {name}")
    return path


def run_process(command, **kwargs):
    return subprocess.run(command, **kwargs)


def start_process(command, **kwargs):
    return subprocess.Popen(command, **kwargs)
