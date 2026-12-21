"""Shared configuration checks that run without ROS or CUDA."""

import copy
import hashlib
import importlib
import os
import sys
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

from mapping_fixture import mapping_values

POLICY_ROOT_DIR = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(POLICY_ROOT_DIR))
import pytest
from catbot_policy.configuration import validate_mapping
from catbot_policy.files import sha256_file
from catbot_policy.worker_launch import WorkerLaunchOptions, WorkerLaunchSpec
from catbot_supervisor_orin.process import run_process


class ConfigurationTests(unittest.TestCase):
    def test_worker_resolution_and_environment_isolation(self):
        with tempfile.TemporaryDirectory() as directory:
            project = Path(directory).resolve()
            environment = project / ".venv-cuda"
            with pytest.raises(ValueError, match="Prepare"):
                WorkerLaunchSpec.build(
                    project,
                    "uv",
                    ["worker.py"],
                    WorkerLaunchOptions(
                        device="cuda:0", environment="auto", sync="auto"
                    ),
                )
            (environment / "bin").mkdir(parents=True)
            (environment / "bin/python").touch()
            with patch.dict(
                os.environ,
                {
                    "PYTHONPATH": "ros",
                    "PYTHONHOME": "ros",
                    "VIRTUAL_ENV": "ros",
                    "UV_PROJECT_ENVIRONMENT": "wrong",
                    "PATH": "keep",
                },
            ):
                spec = WorkerLaunchSpec.build(
                    project,
                    "uv",
                    ["worker.py"],
                    WorkerLaunchOptions(
                        device="cuda:0",
                        environment="auto",
                        sync="auto",
                        python="3.14",
                    ),
                )
            assert spec.command == [
                "uv",
                "run",
                "--no-sync",
                "--project",
                str(project),
                "--python",
                "3.14",
                "python",
                "worker.py",
                "--device",
                "cuda:0",
            ]
            assert spec.environment["UV_PROJECT_ENVIRONMENT"] == str(environment)
            assert spec.environment["PATH"] == "keep"
            for key in ("PYTHONPATH", "PYTHONHOME", "VIRTUAL_ENV"):
                assert key not in spec.environment
            assert WorkerLaunchSpec.resolve("cpu", project, "auto", "auto") == (
                "",
                True,
            )
            assert WorkerLaunchSpec.resolve("cuda", project, "", "true") == ("", True)
            with pytest.raises(ValueError, match="Worker sync options"):
                WorkerLaunchSpec.resolve("cpu", project, "", "invalid")

    def test_mapping_rejections(self):
        mapping = mapping_values()
        validate_mapping(mapping)
        for key, value in [
            ("actuator_names", ["a"] * 12),
            ("signs", [0] * 12),
            ("offsets_degrees", [float("nan")] * 12),
            ("minimum_degrees", mapping["maximum_degrees"]),
            ("maximum_degrees", [0] * 11),
        ]:
            invalid = copy.deepcopy(mapping)
            invalid[key] = value
            with (
                self.subTest(key=key),
                pytest.raises(
                    ValueError, match=r"Mapping|Joint mapping|maximum_degrees"
                ),
            ):
                validate_mapping(invalid)

    def test_streaming_digest(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "data"
            for data in (b"", b"catbot" * 400000):
                path.write_bytes(data)
                assert sha256_file(path) == hashlib.sha256(data).hexdigest()


def test_isolated_worker_can_import_mapping_validation():
    catbot_policy = importlib.import_module("catbot_policy")

    runner = Path(catbot_policy.__file__).parent / "inference" / "run_worker.py"
    spec = WorkerLaunchSpec.build(runner.parent, "uv", [])
    code = (
        "import runpy, sys; runpy.run_path(sys.argv[1]); "
        "from catbot_policy.configuration import validate_mapping; "
        "validate_mapping(__import__('json').loads(sys.argv[2]))"
    )
    json = importlib.import_module("json")

    result = run_process(
        [sys.executable, "-I", "-c", code, str(runner), json.dumps(mapping_values())],
        env=spec.environment,
        capture_output=True,
        text=True,
        check=False,
    )
    assert result.returncode == 0, result.stderr
