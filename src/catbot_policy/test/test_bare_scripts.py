"""Bare-script entry points must import without ROS or PYTHONPATH.

pull_policy.py (uv script) and inference/setup_environment.py (plain python3)
are documented as runnable from a bare checkout. Both reach
catbot_description through catbot_policy.configuration, so each script
bootstraps sys.path itself (mirroring inference/run_worker.py). These checks
run the scripts in a subprocess with PYTHONPATH stripped; the test
interpreter already provides torch for the policy suite, so no network or
ROS is needed.
"""

import os
import subprocess
import sys
import unittest
from pathlib import Path

from catbot_supervisor_orin.process import run_process

POLICY_ROOT = Path(__file__).resolve().parents[1]
SCRIPTS = (
    POLICY_ROOT / "pull_policy.py",
    POLICY_ROOT / "catbot_policy" / "inference" / "setup_environment.py",
)


class BareScriptTests(unittest.TestCase):
    def test_help_without_pythonpath(self):
        env = {
            key: value
            for key, value in os.environ.items()
            if key not in ("PYTHONPATH", "CATBOT_DESCRIPTION_PACKAGE_ROOT")
        }
        for script in SCRIPTS:
            with self.subTest(script=script.name):
                result = run_process(
                    [sys.executable, str(script), "--help"],
                    check=False,
                    capture_output=True,
                    text=True,
                    env=env,
                    timeout=120,
                )
                self.assertEqual(result.returncode, 0, result.stderr)
                self.assertIn("usage:", result.stdout)


if __name__ == "__main__":
    unittest.main()
