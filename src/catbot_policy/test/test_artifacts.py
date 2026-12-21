"""Local selection cases; no ROS, Torch, W&B or hardware required."""

import json
import sys
import tempfile
import unittest
from pathlib import Path

POLICY_ROOT_DIR = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(POLICY_ROOT_DIR))

import pytest
from catbot_policy.artifacts import (
    DEFAULT_ENTITY,
    checkpoint_name,
    resolve_downloaded,
    run_path,
)


class ArtifactTests(unittest.TestCase):
    def test_defaults_and_numeric_selection(self):
        with tempfile.TemporaryDirectory() as directory:
            cache = Path(directory).resolve()

            def model(number, suffix="a"):
                root = (
                    cache
                    / DEFAULT_ENTITY
                    / "catbot"
                    / "ow4nsasy"
                    / f"model_{number}-{suffix}"
                )
                (root / "bundle").mkdir(parents=True)
                for name in (
                    "config.json",
                    "model.xml",
                    "manifest.json",
                    "bundle/policy.pt",
                    "bundle/policy.json",
                ):
                    (root / name).touch()
                (root / "bundle/source.json").write_text(
                    json.dumps(
                        {
                            "run": f"{DEFAULT_ENTITY}/catbot/ow4nsasy",
                            "checkpoint": f"model_{number}.pt",
                        }
                    )
                )
                return root

            older = model(9)
            newer = model(19999)
            (cache / "selected").symlink_to(older, target_is_directory=True)
            assert resolve_downloaded(cache) == older
            assert resolve_downloaded(cache, "ow4nsasy") == newer
            assert resolve_downloaded(cache, "ow4nsasy", "9") == older
            assert (
                resolve_downloaded(
                    cache, f"{DEFAULT_ENTITY}/catbot/ow4nsasy", "model_9.pt"
                )
                == older
            )
            for run, checkpoint in (
                ("missing", ""),
                ("ow4nsasy", "42"),
                ("../escape", ""),
                ("", "9"),
            ):
                with (
                    self.subTest(run=run, checkpoint=checkpoint),
                    pytest.raises(ValueError, match="Downloaded models:"),
                ):
                    resolve_downloaded(cache, run, checkpoint)
            model(19999, "b")
            with pytest.raises(ValueError, match="Multiple exports match"):
                resolve_downloaded(cache, "ow4nsasy")

    def test_downloader_shorthand(self):
        assert run_path("ow4nsasy") == f"{DEFAULT_ENTITY}/catbot/ow4nsasy"
        with pytest.raises(TypeError, match="Run must be a string"):
            run_path(123)
        assert checkpoint_name("19999") == "model_19999.pt"
        assert checkpoint_name("model_19999.pt") == "model_19999.pt"
        for value in ("-1", "../../model_1.pt", "1.5"):
            with (
                self.subTest(value=value),
                pytest.raises(ValueError, match="Checkpoint must be"),
            ):
                checkpoint_name(value)
