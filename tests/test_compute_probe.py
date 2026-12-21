"""ComputeProbe spawns the isolated policy worker; moved from Catbot with
catbot_policy (the probe imports catbot_policy.worker_launch lazily)."""

import time
from pathlib import Path

from catbot_policy.configuration import POLICY_DEFAULTS
from catbot_supervisor_orin.preflight import ComputeProbe

PROJECT_ROOT_DIR = Path(__file__).resolve().parents[1]


def test_compute_probe_uses_isolated_worker_and_finishes_without_ros_blocking(tmp_path):
    fake = PROJECT_ROOT_DIR / "external/Catbot/tests/fixtures/fake_worker.py"
    parameters = {
        **POLICY_DEFAULTS,
        "policy_worker_project": str(tmp_path),
        "policy_uv_executable": str(fake),
    }
    probe = ComputeProbe(parameters)
    try:
        probe.start(time.monotonic())
        deadline = time.monotonic() + 3
        while probe.child is not None and time.monotonic() < deadline:
            probe.tick(time.monotonic())
            time.sleep(0.01)
        assert probe.available
        assert not probe.reason
    finally:
        probe.close()
