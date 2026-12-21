"""Explicit CPU end-to-end check using real isolated policy and physics workers.

Run separately from the CI fake-worker suite with CATBOT_SIM_RUN pointing to a
prepared synthetic run (config.json/model.xml/training-bundle) and
CATBOT_SIM_ENVIRONMENT pointing to the prepared Python 3.14 worker environment.
"""

import contextlib
import json
import os
import signal
import subprocess
import time
from pathlib import Path

import pytest
import rclpy
from catbot_supervisor_orin.process import start_process
from mapping_fixture import profile_values
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from std_srvs.srv import Trigger

from catbot_description import load_profile, profile_hash
from catbot_interfaces.msg import ActuatorPositionCommand, PolicyFeedback, PolicyMetrics

pytestmark = pytest.mark.ros
PROJECT_ROOT_DIR = Path(__file__).resolve().parents[1]


def test_all_local_simulation_with_real_workers(tmp_path):
    run = Path(os.environ["CATBOT_SIM_RUN"])
    environment = os.environ["CATBOT_SIM_ENVIRONMENT"]
    saved = json.loads((run / "config.json").read_text())
    model = dict(saved["robot"])
    model["upper_length_m"] *= 1.02
    profile = load_profile(
        {
            **profile_values(),
            "schema_version": 3,
            "model": model,
            "world": {"timestep_seconds": 0.001},
        }
    )
    command = [
        "ros2",
        "launch",
        "catbot_launcher",
        "simulation_orin.launch.py",
        "enable_camera:=false",
        "enable_foxglove:=false",
        "orin_device:=cpu",
        "enable_diagnostics:=false",
        "robot_description:=" + json.dumps(profile),
        f"run_directory:={run}",
        f"policy_bundle:={run / 'training-bundle'}",
        f"rollout_repository:={PROJECT_ROOT_DIR / 'external/catbot_sim_rollout'}",
        (
            "policy_worker_project:="
            f"{PROJECT_ROOT_DIR / 'src/catbot_policy/catbot_policy/inference'}"
        ),
        f"worker_environment:={environment}",
        "worker_sync:=false",
        f"policy_worker_environment:={environment}",
        "policy_worker_sync:=false",
        "startup_timeout:=180.0",
        "policy_startup_timeout:=180.0",
        # CPU physics is allowed to run slower than wall-clock control cadence.
        "command_timeout:=30.0",
        "worker_timeout:=30.0",
        "policy_worker_timeout:=30.0",
    ]
    rclpy.init()
    node = rclpy.create_node("real_simulation_probe")
    contracts, actions, feedback, policy_metrics, physics_metrics = [], [], [], [], []
    node.create_subscription(
        String,
        "/policy/contract",
        contracts.append,
        QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
    )
    node.create_subscription(
        ActuatorPositionCommand, "/body/control/position", actions.append, 1
    )
    node.create_subscription(
        PolicyFeedback,
        "/policy/feedback",
        feedback.append,
        QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT),
    )
    node.create_subscription(PolicyMetrics, "/policy/metrics", policy_metrics.append, 1)
    node.create_subscription(String, "/simulation/metrics", physics_metrics.append, 1)
    run_client = node.create_client(Trigger, "/rpi/supervisor/run")
    run_future = None
    log = tmp_path / "launch.log"
    process = None
    try:
        with log.open("w") as output:
            process = start_process(
                command, stdout=output, stderr=subprocess.STDOUT, start_new_session=True
            )
            deadline = time.monotonic() + 210
            while time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=0.1)
                assert process.poll() is None, log.read_text()
                if (
                    run_future is None
                    and contracts
                    and feedback
                    and run_client.service_is_ready()
                ):
                    assert not actions
                    run_future = run_client.call_async(Trigger.Request())
                if run_future is not None and run_future.done():
                    assert run_future.result().success, run_future.result().message
                if (
                    len(actions) > 3
                    and len(feedback) > 3
                    and policy_metrics
                    and policy_metrics[-1].published_hz > 0
                    and physics_metrics
                    and json.loads(physics_metrics[-1].data)["physics_control_hz"] > 0
                ):
                    break
            assert contracts, log.read_text()
            assert len(actions) > 3, log.read_text()
            assert len(feedback) > 3, log.read_text()
            contract = json.loads(contracts[-1].data)
            assert contract["version"] == 2
            assert contract["robot_profile_sha256"] == profile_hash(profile)
            assert contract["model_sha256"] != contract["source_model_sha256"]
            assert policy_metrics, log.read_text()
            assert policy_metrics[-1].published_hz > 0, log.read_text()
            physics = json.loads(physics_metrics[-1].data) if physics_metrics else {}
            assert physics.get("physics_control_hz", 0) > 0, log.read_text()
            assert physics["real_time_factor"] > 0
            assert feedback[-1].stamp != feedback[0].stamp
            assert "orin_supervisor" not in node.get_node_names()
    finally:
        if process is not None:
            with contextlib.suppress(ProcessLookupError):
                os.killpg(process.pid, signal.SIGINT)
            try:
                process.wait(timeout=15)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGKILL)
                process.wait(timeout=5)
        node.destroy_node()
        rclpy.shutdown()
