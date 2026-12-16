"""Real pipes/process groups with no uv, torch, or ROS worker dependency."""

import inspect
import json
import os
import signal
import subprocess
import sys
from pathlib import Path

import pytest
from catbot_policy.configuration import POLICY_DEFAULTS
from catbot_policy.worker_client import WorkerClient, rust_launch_spec
from catbot_policy.worker_launch import WorkerLaunchSpec

FAKE = Path(__file__).resolve().parents[3] / "external/Catbot/tests/fixtures/fake_worker.py"


@pytest.fixture
def worker_factory(tmp_path, monkeypatch):
    (tmp_path / "run_worker.py").touch()
    (tmp_path / "uv.lock").touch()
    children = []
    real_popen = subprocess.Popen

    def spawn(*args, **kwargs):
        child = real_popen(*args, **kwargs)
        children.append(child)
        return child

    monkeypatch.setattr(subprocess, "Popen", spawn)
    monkeypatch.setattr(
        WorkerLaunchSpec,
        "build",
        lambda *a, **k: WorkerLaunchSpec(
            [sys.executable, str(FAKE)], os.environ.copy()
        ),
    )
    clients = []

    def make(mode):
        monkeypatch.setenv("FAKE_WORKER_MODE", mode)
        client = WorkerClient(tmp_path, "", "unused", "", "", 0.25, 1, 0.3)
        clients.append(client)
        return client

    yield make
    for client in clients:
        client.close()
    assert all(child.poll() is not None for child in children), "Leaked worker process"


@pytest.mark.parametrize(
    ("mode", "error"),
    [
        ("timeout", "timed out"),
        ("oversized", "oversized"),
        ("version", "Unsupported"),
        ("malformed", "Expecting"),
        ("array", "Unsupported"),
    ],
)
def test_invalid_startup_reaps_worker(worker_factory, mode, error):
    with pytest.raises(RuntimeError, match=error):
        worker_factory(mode)


def test_protocol_round_trip(worker_factory):
    client = worker_factory("ready")
    client.send({"type": "ping", "id": 7})
    assert client.events.get(timeout=2)["request"] == {
        "version": 1,
        "type": "ping",
        "id": 7,
    }
    client.close()
    client.close()
    assert not client.thread.is_alive()


def test_shutdown_escalates_to_sigkill(worker_factory):
    client = worker_factory("ignore_term")
    client.close()
    assert client.process.returncode == -signal.SIGKILL
    assert not client.thread.is_alive()


def _rust_bundle(tmp_path, *, onnx=True, digest="a" * 64):
    bundle = tmp_path / "bundle"
    bundle.mkdir()
    metadata = {}
    if digest is not None:
        metadata["policy_onnx_sha256"] = digest
    (bundle / "policy.json").write_text(json.dumps(metadata))
    if onnx:
        (bundle / "policy.onnx").write_bytes(b"onnx")
    binary = tmp_path / "catbot-policy-worker"
    binary.write_bytes(b"binary")
    return bundle, binary


def test_rust_backend_is_explicit_opt_in():
    assert POLICY_DEFAULTS["policy_worker_backend"] == "python"
    assert POLICY_DEFAULTS["policy_worker_rust_binary"] == ""
    assert inspect.signature(WorkerClient).parameters["backend"].default == "python"


@pytest.mark.parametrize(
    ("kwargs", "error"),
    [
        ({"device": "cuda:0"}, "CPU-only"),
        ({"device": "tpu"}, "policy_device"),
        ({"mapping": "mapping.json", "mapping_json": "{}"}, "not both"),
    ],
)
def test_rust_launch_gates_fail_before_spawn(tmp_path, kwargs, error):
    bundle, binary = _rust_bundle(tmp_path)
    values = {
        "rust_binary": str(binary),
        "bundle": str(bundle),
        "mapping": "",
        "mapping_json": "",
        "feedback_timeout": 0.25,
        "ack_timeout": 1,
        "device": "cpu",
    }
    values.update(kwargs)
    with pytest.raises(ValueError, match=error):
        rust_launch_spec(**values)


@pytest.mark.parametrize(
    ("onnx", "digest"),
    [(False, "a" * 64), (True, None), (True, "not-a-hash")],
)
def test_rust_launch_requires_onnx_file_and_hash(tmp_path, onnx, digest):
    bundle, binary = _rust_bundle(tmp_path, onnx=onnx, digest=digest)
    with pytest.raises(ValueError, match="policy.onnx"):
        rust_launch_spec(str(binary), str(bundle), "", "", 0.25, 1, "cpu")


def test_rust_launch_spec_passes_mapping_json(tmp_path):
    bundle, binary = _rust_bundle(tmp_path)
    spec = rust_launch_spec(
        str(binary), str(bundle), "", '{"actuator_names": []}', 0.25, 1, "cpu"
    )
    assert spec.command[0] == str(binary)
    assert spec.command[-2:] == ["--mapping-json", '{"actuator_names": []}']
