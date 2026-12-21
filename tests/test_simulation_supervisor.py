"""Simulation service/gate behavior with only ROS and child processes doubled."""

import importlib.util
import json
import sys
from pathlib import Path
from types import ModuleType
from unittest.mock import Mock

import pytest

PROJECT_ROOT_DIR = Path(__file__).resolve().parents[1]
GOLDEN = json.loads(
    (PROJECT_ROOT_DIR / "external/Catbot/tests/fixtures/contract.json").read_text()
)


class Message:
    def __init__(self, **kwargs):
        self.__dict__.update(kwargs)


@pytest.fixture
def supervisor(monkeypatch, tmp_path):
    mapping = tmp_path / "mapping.json"
    mapping.write_text(json.dumps(GOLDEN["mapping"]))
    clock = [100.0]

    class Node:
        def __init__(self, name):
            self.publishers, self.services = {}, {}

        def declare_parameter(self, name, default):
            return Message(value=str(mapping) if name == "mapping_file" else default)

        def create_publisher(self, kind, topic, qos):
            self.publishers[topic] = Mock()
            return self.publishers[topic]

        def create_subscription(self, *args):
            pass

        def create_service(self, kind, name, callback):
            self.services[name] = callback

        def create_timer(self, *args):
            pass

        def get_clock(self):
            return Message(
                now=lambda: Message(
                    nanoseconds=int(clock[0] * 1e9),
                    to_msg=lambda: Message(sec=int(clock[0]), nanosec=0),
                )
            )

        def destroy_node(self):
            pass

    for name, members in {
        "rclpy": {
            "init": Mock(),
            "spin": Mock(),
            "ok": lambda: True,
            "shutdown": Mock(),
        },
        "rclpy.node": {"Node": Node},
        "rclpy.qos": {
            "QoSProfile": Message,
            "DurabilityPolicy": Message(TRANSIENT_LOCAL=1),
        },
        "std_msgs.msg": {"String": Message},
        "std_srvs.srv": {"Trigger": Message(Request=Message)},
        "catbot_interfaces.msg": dict.fromkeys(
            (
                "ActuatorPositionCommand",
                "OrinHeartbeat",
                "PolicyAction",
                "PolicyActionAck",
                "PolicyReady",
                "SupervisorStatus",
            ),
            Message,
        ),
        "catbot_interfaces.srv": {
            "GetSupervisorStatus": Message,
            "SupervisorJob": Message,
        },
    }.items():
        module = ModuleType(name)
        module.__dict__.update(members)
        monkeypatch.setitem(sys.modules, name, module)
    path = PROJECT_ROOT_DIR / "src/catbot_sim/catbot_sim/supervisor.py"
    spec = importlib.util.spec_from_file_location("simulation_supervisor_test", path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    monkeypatch.setattr(module, "time", Message(monotonic=lambda: clock[0]))
    node = module.SimulationSupervisor()
    node.jobs = Mock()
    node.jobs.commands = {}
    node.jobs.errors = {}
    node.jobs.status.return_value = {"policy": {"state": "stopped"}}
    node.jobs.running.return_value = False
    node.jobs.is_stopped.return_value = True
    node.jobs.wait_stopped.return_value = True

    def start(name):
        node.jobs.running.return_value = True
        node.jobs.is_stopped.return_value = False

    def stop(name, now):
        node.jobs.running.return_value = False
        node.jobs.is_stopped.return_value = True

    node.jobs.start.side_effect = start
    node.jobs.stop.side_effect = stop
    return node, clock, module


def invoke(node, operation):
    return getattr(node, operation)(Message(), Message())


def ready(node, **overrides):
    node.readiness(
        Message(
            **{
                "session": node.session,
                "verified": True,
                "ready": True,
                "bundle_id": "a" * 64,
                "detail": "ready",
                **overrides,
            }
        )
    )


def action(node, clock, **overrides):
    node.action(
        Message(
            **{
                "session": node.session,
                "sequence": node.sequence + 1,
                "stamp": Message(sec=int(clock[0]), nanosec=int(clock[0] % 1 * 1e9)),
                "command": Message(
                    actuator_names=GOLDEN["mapping"]["actuator_names"],
                    positions_degrees=GOLDEN["mapping"]["offsets_degrees"],
                ),
                **overrides,
            }
        )
    )


def test_standby_start_run_pause_stop_and_fresh_session(supervisor):
    node, clock, _ = supervisor
    node.tick()
    node.jobs.start.assert_not_called()
    assert node.status.publish.call_args.args[0].mode == "holding"
    assert not node.status.publish.call_args.args[0].hardware_ready
    # Simulation has no hardware preflight; the heartbeat must not claim one.
    assert not node.heartbeat.publish.call_args.args[0].preflight_passed
    reply = node.job(Message(name="policy", operation="start"), Message())
    assert reply.success
    assert node.mode == "holding"
    command = node.jobs.commands["policy"]
    assert command[:3] == [sys.executable, "-m", "catbot_policy.node"]
    assert "supervised_actions:=true" in command
    assert "require_provider_contract:=true" in command
    ready(node)
    action(node, clock)
    node.positions.publish.assert_not_called()
    session = node.session
    assert invoke(node, "run").success
    assert node.session != session
    ready(node)
    action(node, clock)
    assert node.mode == "running"
    node.positions.publish.assert_called_once()
    assert node.ack.publish.call_args.args[0].forwarded
    assert invoke(node, "idle").success
    clock[0] += 100
    action(node, clock)
    node.tick()
    assert node.mode == "holding"
    assert not node.ack.publish.call_args.args[0].forwarded
    node.positions.publish.assert_called_once()
    assert invoke(node, "policy_stop").success
    assert len(node.session) == 0
    node.tick()
    assert node.mode == "holding"


def test_timeout_is_latched_and_requires_recovery(supervisor):
    node, clock, _ = supervisor
    invoke(node, "run")
    ready(node)
    action(node, clock)
    node.physics_initialized(Message(data="ready"))
    clock[0] += 1
    node.tick()
    assert node.mode == "fault"
    assert "timed out" in node.reason
    action(node, clock)
    node.positions.publish.assert_called_once()
    assert not invoke(node, "run").success
    invoke(node, "idle")
    invoke(node, "policy_stop")
    assert node.mode == "fault"
    assert invoke(node, "recover").success
    assert node.mode == "holding"
    assert not node.fault_reason
    assert invoke(node, "run").success
    old_sequence = node.sequence
    action(node, clock, session="old-process")
    assert node.sequence == old_sequence
    node.positions.publish.assert_called_once()


@pytest.mark.parametrize(
    "failure",
    ["stale", "future", "nan", "unknown", "bounds", "incomplete", "duplicate"],
)
def test_invalid_actions_never_reach_bridge(supervisor, failure):
    node, clock, _ = supervisor
    invoke(node, "run")
    ready(node)
    values = list(GOLDEN["mapping"]["offsets_degrees"])
    names = list(GOLDEN["mapping"]["actuator_names"])
    stamp = Message(sec=100, nanosec=0)
    if failure == "stale":
        stamp.sec = 90
    elif failure == "future":
        stamp.sec = 110
    elif failure == "nan":
        values[0] = float("nan")
    elif failure == "unknown":
        names[0] = "unknown"
    elif failure == "bounds":
        values[0] = 1e6
    elif failure == "incomplete":
        names.pop()
        values.pop()
    else:
        names[0] = names[1]
    action(
        node,
        clock,
        stamp=stamp,
        command=Message(actuator_names=names, positions_degrees=values),
    )
    node.positions.publish.assert_not_called()
    assert node.mode == "fault"
    assert not node.ack.publish.call_args.args[0].forwarded


def test_readiness_replay_and_process_exit(supervisor):
    node, clock, _ = supervisor
    invoke(node, "run")
    ready(node, session="old")
    action(node, clock)
    node.positions.publish.assert_not_called()
    ready(node)
    action(node, clock)
    action(node, clock, sequence=node.sequence)
    node.positions.publish.assert_called_once()
    node.jobs.errors["policy"] = "job exited (1)"
    node.jobs.running.return_value = False
    node.jobs.is_stopped.return_value = True
    node.tick()
    assert node.mode == "fault"
    assert not node.heartbeat.publish.call_args.args[0].policy_present
    reply = node.get_status(Message(name="policy"), Message())
    assert reply.success
    assert json.loads(reply.status_json)["policy"]["error"] == "job exited (1)"


def test_startup_timeout_and_emergency(supervisor):
    node, clock, _ = supervisor
    invoke(node, "run")
    clock[0] += node.startup_timeout + 1
    node.tick()
    assert node.mode == "fault"
    assert "startup" in node.reason
    invoke(node, "recover")
    assert invoke(node, "emergency").success
    assert not invoke(node, "run").success
    reply = node.job(Message(name="policy", operation="clear_errors"), Message())
    assert reply.success
    assert node.mode == "holding"


def test_invalid_job_requests_are_refused_without_latching_a_fault(supervisor):
    node, _, _ = supervisor
    reply = node.job(Message(name="camera", operation="start"), Message())
    assert not reply.success
    assert not node.fault_reason
    assert node.mode == "holding"
    reply = node.job(Message(name="policy", operation="launch"), Message())
    assert not reply.success
    assert not node.fault_reason
    assert node.mode == "holding"
    # A valid request still works afterwards, with no recovery needed.
    assert invoke(node, "run").success


def test_failed_stop_does_not_claim_recovered(supervisor):
    node, _, _ = supervisor
    invoke(node, "run")
    node.jobs.wait_stopped.return_value = False
    assert not invoke(node, "recover").success
    assert node.mode == "fault"
