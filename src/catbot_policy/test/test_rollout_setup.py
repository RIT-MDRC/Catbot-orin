"""Simulator setup must not sync the caller's CUDA environment."""

import json
import os
import subprocess
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

import pytest
from catbot_policy.rollout_setup import find_rollout_repository, prepare_rollout


class RolloutSetupTests(unittest.TestCase):
    def setUp(self):
        temporary = tempfile.TemporaryDirectory()
        self.addCleanup(temporary.cleanup)
        self.root = Path(temporary.name).resolve()
        self.repository = self.root / "external/catbot_sim_rollout"
        worker = self.repository / "src/catbot_rollout/worker.py"
        worker.parent.mkdir(parents=True)
        worker.touch()
        self.project = self.repository / "pyproject.toml"
        self.project.write_text(
            '[tool.uv.sources]\ncatbot-mujoco = { git = "ssh://example/repo", rev = "'
            + "a" * 40
            + '" }\n'
        )
        self.lock = self.repository / "uv.lock"
        self.lock.write_text("original lock")
        self.manifest = self.root / "manifest.json"
        self.manifest.write_text(json.dumps({"git_revision": "b" * 40}))

    def test_workspace_discovery_and_isolated_environment(self):
        with patch("pathlib.Path.cwd", return_value=self.root):
            assert find_rollout_repository() == self.repository
        with (
            patch.dict(
                os.environ,
                {
                    "UV_PROJECT_ENVIRONMENT": "/gpu/.venv-cuda",
                    "VIRTUAL_ENV": "/gpu/.venv-cuda",
                    "PYTHONPATH": "/ros",
                },
            ),
            patch("catbot_policy.rollout_setup.run_process") as run,
            patch(
                "catbot_policy.rollout_setup.resolve_executable",
                return_value="uv",
            ),
        ):
            prepare_rollout(self.repository, self.root)
        assert "b" * 40 in self.project.read_text()
        assert run.call_count == 3
        for call in run.call_args_list:
            env = call.kwargs["env"]
            assert env["UV_PROJECT_ENVIRONMENT"] == str(self.repository / ".venv")
            assert "VIRTUAL_ENV" not in env
            assert "PYTHONPATH" not in env
        assert run.call_args.args[0][0] == str(self.repository / ".venv/bin/python")

    def test_failures_restore_dependency_files(self):
        for failed_step in range(3):
            with self.subTest(failed_step=failed_step):
                project = self.project.read_bytes()

                def execute(*args, failed_step=failed_step, **kwargs):
                    self.lock.write_text("changed lock")
                    execute.calls += 1
                    if execute.calls == failed_step + 1:
                        raise subprocess.CalledProcessError(1, args[0])

                execute.calls = 0
                with (
                    patch(
                        "catbot_policy.rollout_setup.run_process",
                        side_effect=execute,
                    ),
                    patch(
                        "catbot_policy.rollout_setup.resolve_executable",
                        return_value="uv",
                    ),
                    pytest.raises(RuntimeError, match="policy selection unchanged"),
                ):
                    prepare_rollout(self.repository, self.root)
                assert self.project.read_bytes() == project
                assert self.lock.read_text() == "original lock"

    def test_invalid_revision_never_runs_uv(self):
        self.manifest.write_text(json.dumps({"git_revision": "main"}))
        with patch("catbot_policy.rollout_setup.run_process") as run:
            with pytest.raises(ValueError, match="full git_revision"):
                prepare_rollout(self.repository, self.root)
            run.assert_not_called()
