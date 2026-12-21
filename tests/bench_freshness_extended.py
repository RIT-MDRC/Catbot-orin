"""Extended benchmarks for the supervisor freshness hot paths.

Companion to bench_supervisor_freshness.py (best-of-5 means). This
script reports per-call latency distributions (p50/p95/p99) for the
same paths, adds the Orin start-gate derivations, the Pi per-tick
health/fault helpers, and the policy worker JSON-lines serialization
cost, and finishes with a sustained 50 Hz jitter run and a
tracemalloc allocation profile of the gate heartbeat+check cycle.

Usage: python3 bench_freshness_extended.py [source-root] [--jitter-seconds N]
    source-root is a catbot-orin workspace (default: the repository
    this script lives in). Point it at another checkout (e.g. a worktree
    of the pre-fix dev tip) to compare trees. Paths that only exist
    on the fix branch are reported as n/a for trees that lack them.

Method notes:
- Paths estimated below ~2 us/call are timed in batches of 100 calls
  per sample (the batch mean is the sample) because a single
  perf_counter_ns bracket costs a visible fraction of the call.
  Batched rows are labelled (batch-of-100 averaged); their p95/p99
  describe batch means, not individual calls.
- The jitter run drives the gate with a fake clock at a simulated
  50 Hz cadence and sleeps against perf_counter deadlines, so it
  measures the cadence this machine's scheduler sustains, not the
  gate's own cost (which the distribution rows already cover).
"""

import importlib
import json
import logging
import math
import sys
import time
import timeit
import tracemalloc
from pathlib import Path
from types import ModuleType, SimpleNamespace
from unittest.mock import Mock

ARGS = [a for a in sys.argv[1:] if not a.startswith("--")]
PROJECT_ROOT_DIR = (
    Path(ARGS[0]).resolve() if ARGS else Path(__file__).resolve().parents[1]
)
JITTER_SECONDS = 30.0
for index, arg in enumerate(sys.argv):
    if arg == "--jitter-seconds" and index + 1 < len(sys.argv):
        JITTER_SECONDS = float(sys.argv[index + 1])
sys.argv = [sys.argv[0], str(PROJECT_ROOT_DIR)]

TESTS_DIR = Path(__file__).resolve().parent
sys.path.insert(0, str(TESTS_DIR))
for package in (
    "catbot_supervisor",
    "catbot_supervisor_orin",
    "catbot_policy",
    "catbot_description",
):
    sys.path.insert(0, str(PROJECT_ROOT_DIR / "src" / package))
# Pi homing helpers come from the test-only Catbot checkout.
sys.path.insert(0, str(PROJECT_ROOT_DIR / "external/Catbot/src/catbot_supervisor_pi"))

import bench_supervisor_freshness as base
from catbot_supervisor.health import compute_warning, health_reason
from catbot_supervisor.script_errors import ERROR_FIELDS
from catbot_supervisor_orin.preflight import (
    ClockExchange,
    ClockMonitor,
    PreflightLimits,
    verdict,
)
from catbot_supervisor_pi.homing import fault_reason, readiness_reason

logger = logging.getLogger(__name__)

SAMPLES = 20000


def percentile(sorted_values, q):
    index = min(
        len(sorted_values) - 1, max(0, math.ceil(q / 100 * len(sorted_values)) - 1)
    )
    return sorted_values[index]


def describe(name, values_us, note=""):
    values = sorted(values_us)
    mean = sum(values) / len(values)
    logger.info(
        "%-44s n=%6d mean=%9.2f p50=%9.2f p95=%9.2f p99=%9.2f max=%9.2f us %s",
        name,
        len(values),
        mean,
        percentile(values, 50),
        percentile(values, 95),
        percentile(values, 99),
        values[-1],
        note,
    )


def sample_latencies(loop, number):
    """Per-call latencies in us; batched when the call is too fast to bracket."""
    estimate = min(timeit.repeat(loop, repeat=3, number=200)) / 200
    if estimate < 2e-6:
        batch = 100
        samples = []
        for _ in range(max(1, number // batch)):
            start = time.perf_counter_ns()
            for _ in range(batch):
                loop()
            samples.append((time.perf_counter_ns() - start) / batch / 1e3)
        return samples, "(batch-of-100 averaged)"
    samples = []
    for _ in range(number):
        start = time.perf_counter_ns()
        loop()
        samples.append((time.perf_counter_ns() - start) / 1e3)
    return samples, ""


def distribution_section():
    logger.info("== per-call latency distributions ==")
    paths = [
        ("gate.check (healthy)", base.gate_check(), SAMPLES),
        ("gate.action (accept)", base.gate_action(), SAMPLES),
        ("gate.heartbeat cycle (probe+heartbeat)", base.gate_heartbeat(), SAMPLES),
        ("policy_lifecycle (active)", base.lifecycle(), SAMPLES),
        ("pi_link_status (connected)", base.link_status(), SAMPLES),
        ("clock verdict+status", base.clock_status(), SAMPLES),
        ("policy tick+poll (step)", base.policy_step(), 5000),
    ]
    for name, loop, number in paths:
        values, note = sample_latencies(loop, number)
        describe(name, values, note)


# ---------------------------------------------------------------- Orin gates


def load_orin_module():
    """Import catbot_supervisor_orin.orin with ROS modules stubbed out."""

    class AnyModule(ModuleType):
        def __getattr__(self, name):
            cls = type(name, (), {})
            setattr(self, name, cls)
            return cls

    stubs = {
        "rclpy": {},
        "rclpy.callback_groups": {"MutuallyExclusiveCallbackGroup": object},
        "rclpy.executors": {"MultiThreadedExecutor": object},
        "rclpy.node": {"Node": object},
        "rclpy.qos": dict.fromkeys(("DurabilityPolicy", "QoSProfile"), Mock()),
        "std_msgs.msg": {"String": object, "UInt64": object},
        "std_srvs.srv": {"Trigger": object},
        "catbot_interfaces.msg": {},
        "catbot_interfaces.srv": {
            "GetSupervisorStatus": object,
            "SupervisorJob": object,
        },
    }
    saved = {}
    for name, attrs in stubs.items():
        saved[name] = sys.modules.get(name)
        module = AnyModule(name)
        module.__dict__.update(attrs)
        sys.modules[name] = module
    try:
        orin = importlib.import_module("catbot_supervisor.orin")
    finally:
        for name, previous in saved.items():
            if previous is None:
                sys.modules.pop(name, None)
            else:
                sys.modules[name] = previous
    return orin


def healthy_resources():
    return {"errors": [], "temperature_c": 50.0, "disk_free_bytes": 10**10}


def primed_clock():
    monitor = ClockMonitor()
    monitor.sent(1, 100.0, 10.0)
    monitor.reply(ClockExchange(1, 100.0, 100.01, 100.02, 100.03, 10.01))
    return monitor


def orin_section():
    logger.info("== Orin start-gate derivations ==")
    resources = healthy_resources()
    clock = primed_clock()
    compute = SimpleNamespace(available=True, reason="")
    values, note = sample_latencies(
        lambda: verdict(
            resources, clock, compute, 10.02, PreflightLimits(80.0, 1 << 30)
        ),
        SAMPLES,
    )
    describe("preflight verdict() composition", values, note)
    try:
        orin = load_orin_module()
    except (
        ImportError,
        AttributeError,
    ) as error:  # baseline trees may import differently
        logger.info(
            "orin supervisor methods unavailable: %s: %s", type(error).__name__, error
        )
        return
    supervisor = object.__new__(orin.OrinSupervisor)
    message = SimpleNamespace(
        mode="idle",
        reason="",
        script="",
        hardware_ready=True,
        hardware_readiness_reason="",
        actuator_positions=[],
    )
    supervisor.simulation_mode = False
    supervisor.probe_at = time.monotonic()
    supervisor.pi_status_sample = (message, time.monotonic())
    supervisor.lease_timeout = 1.0
    supervisor.resource_sample = healthy_resources()
    supervisor.clock = primed_clock()
    supervisor.compute = compute
    supervisor.max_temperature = 80.0
    supervisor.min_disk = 1 << 30
    supervisor.boot_at = time.monotonic()

    def fresh(call):
        def loop():
            now = time.monotonic()
            supervisor.probe_at = now
            supervisor.pi_status_sample = (message, now)
            return call()

        return loop

    values, note = sample_latencies(fresh(supervisor.current_pi_status), SAMPLES)
    describe("orin current_pi_status (fresh sample)", values, note)
    values, note = sample_latencies(fresh(supervisor.preflight_reason), SAMPLES)
    describe("orin preflight_reason (connected)", values, note)

    message.hardware_ready = False
    message.hardware_readiness_reason = "Foundation actuator not ready: bench"
    values, note = sample_latencies(fresh(supervisor.policy_start_reason), SAMPLES)
    describe("orin policy_start_reason (not ready)", values, note)

    supervisor.pi_status_sample = None
    supervisor.boot_at = time.monotonic()
    values, note = sample_latencies(supervisor.policy_start_reason, SAMPLES)
    describe("orin policy_start_reason (no status yet)", values, note)

    preflight = importlib.import_module("catbot_supervisor.preflight")

    wait_out = getattr(preflight, "wait_out_refusal", None)
    if wait_out is None:
        logger.info("orin wait_out_refusal polling             n/a (not in this tree)")
    else:
        interval = 0.05
        timeout = 5.0
        expected_iterations = int(timeout / interval) + 1

        def run_wait(probe):
            state = {"now": 0.0}

            def fake_sleep(seconds):
                state["now"] += seconds

            return wait_out(
                probe,
                timeout,
                clock=lambda: state["now"],
                sleep=fake_sleep,
                interval=interval,
            )

        def timed_wait(probe):
            start = time.perf_counter_ns()
            run_wait(probe)
            return (time.perf_counter_ns() - start) / 1e3 / expected_iterations

        samples = [timed_wait(lambda: "bench refusal") for _ in range(200)]
        describe(
            "wait_out_refusal per iteration (trivial probe)",
            samples,
            f"({expected_iterations} iterations per call)",
        )
        samples = [
            timed_wait(lambda: supervisor.start_gate_refusal("policy"))
            for _ in range(50)
        ]
        describe(
            "wait_out_refusal per iteration (gate probe)",
            samples,
            f"({expected_iterations} iterations per call)",
        )


# ---------------------------------------------------------------- Pi helpers


def pi_section():
    logger.info("== Pi per-tick health/fault helpers ==")
    sample = {
        "errors": [],
        "interface_state": "up",
        "temperature_c": 50,
        "system_cpu_headroom_percent": 80,
        "foundation_cpu_percent_one_core": 10,
    }
    values, note = sample_latencies(lambda: health_reason(sample), SAMPLES)
    describe("pi health_reason (healthy sample)", values, note)
    values, note = sample_latencies(lambda: compute_warning(sample), SAMPLES)
    describe("pi compute_warning (healthy sample)", values, note)

    names = tuple(
        f"{leg}{joint}" for leg in ("fl", "fr", "bl", "br") for joint in ("a", "f", "k")
    )
    body = {
        n: SimpleNamespace(
            ready=True,
            heartbeat_available=True,
            axis_state=8,
            **dict.fromkeys(ERROR_FIELDS, 0),
            **{f"{field}_messages": () for field in ERROR_FIELDS},
        )
        for n in names
    }
    values, note = sample_latencies(lambda: fault_reason(body, names), SAMPLES)
    describe("pi fault_reason (12 actuators, healthy)", values, note)
    values, note = sample_latencies(lambda: readiness_reason(body), SAMPLES)
    describe("pi readiness_reason (12 actuators, ready)", values, note)
    body[names[-1]].axis_error_flags = 8
    values, note = sample_latencies(lambda: fault_reason(body, names), SAMPLES)
    describe("pi fault_reason (last actuator faulted)", values, note)


# ---------------------------------------------------------------- JSON lines


def json_section():
    logger.info("== policy worker JSON-lines serialization ==")
    feedback_fields = importlib.import_module("catbot_policy.protocol").FEEDBACK_FIELDS
    version = importlib.import_module("catbot_policy.protocol").VERSION

    feedback = {name: [0.0] * size for name, size in feedback_fields}
    feedback["base_height_quaternion"] = [0.4, 1.0, 0.0, 0.0, 0.0]
    request = {
        "type": "step",
        "id": 1234,
        "feedback": feedback,
        "feedback_received": 100.02,
        "command": [0.1, 0.0, 0.0],
        "startup_hold": False,
    }
    names = [f"joint_{index}" for index in range(12)]
    response = {
        "type": "action",
        "id": 1234,
        "actuator_names": names,
        "positions_degrees": [0.5] * 12,
        "inference_seconds": 0.001,
    }

    def encode(message):
        return (
            json.dumps({"version": version, **message}, allow_nan=False) + "\n"
        ).encode()

    request_line = encode(request)
    response_line = encode(response)
    logger.info(
        "payload sizes: step request %s bytes, action response %s bytes",
        len(request_line),
        len(response_line),
    )
    values, note = sample_latencies(lambda: encode(request), SAMPLES)
    describe("json encode step request", values, note)
    values, note = sample_latencies(lambda: json.loads(request_line), SAMPLES)
    describe("json decode step request", values, note)
    values, note = sample_latencies(lambda: encode(response), SAMPLES)
    describe("json encode action response", values, note)
    values, note = sample_latencies(lambda: json.loads(response_line), SAMPLES)
    describe("json decode action response", values, note)

    def round_trip():
        json.loads(encode(request))
        json.loads(encode(response))

    values, note = sample_latencies(round_trip, SAMPLES)
    describe("json round trip (step + action)", values, note)


# ---------------------------------------------------------------- jitter


def jitter_section():
    logger.info("== sustained 50 Hz gate cycle (jitter, %.0f s) ==", JITTER_SECONDS)
    gate = base.healthy_gate()
    state = {"now": 10.02, "sequence": 1}
    period = 0.02
    lateness = []
    work = []
    intervals = []
    start = time.perf_counter()
    deadline = start
    previous_wake = None
    while time.perf_counter() - start < JITTER_SECONDS:
        deadline += period
        while True:
            remaining = deadline - time.perf_counter()
            if remaining <= 0:
                break
            if remaining > 0.0015:
                time.sleep(remaining - 0.001)
            # final stretch busy-waits for a tighter cadence
        wake = time.perf_counter()
        if previous_wake is not None:
            intervals.append((wake - previous_wake) * 1e6)
        previous_wake = wake
        lateness.append((wake - deadline) * 1e6)
        work_start = time.perf_counter()
        state["now"] += period
        state["sequence"] += 1
        now = state["now"]
        probe = gate.probe(now)
        gate.heartbeat("session", state["sequence"], False, probe, now)
        gate.action_at = now
        gate.check(now)
        work.append((time.perf_counter() - work_start) * 1e6)
    misses = sum(
        1
        for late, busy in zip(lateness, work, strict=False)
        if late + busy > period * 1e6
    )
    logger.info(
        "ticks=%s deadline_misses(lateness+work>period)=%s", len(lateness), misses
    )
    describe("tick lateness vs schedule", lateness)
    describe("tick work (heartbeat+check)", work)
    describe("inter-tick interval", intervals)


# ---------------------------------------------------------------- allocation


def allocation_section():
    """Live-set growth per cycle: what the cycle's bookkeeping retains.

    tracemalloc snapshots only see live blocks, so a snapshot diff
    cannot measure gross churn; what it measures exactly is retained
    growth (the leak/accumulation question for a 50 Hz loop) plus the
    peak live traced bytes while the loop runs.
    """
    logger.info("== allocation per gate heartbeat+check cycle (tracemalloc) ==")
    gc = importlib.import_module("gc")

    gate = base.healthy_gate()
    state = {"now": 10.02, "sequence": 1}

    def cycle():
        state["now"] += 0.05
        state["sequence"] += 1
        now = state["now"]
        probe = gate.probe(now)
        gate.heartbeat("session", state["sequence"], False, probe, now)
        gate.action_at = now
        gate.check(now)

    for _ in range(500):
        cycle()
    gc.collect()
    tracemalloc.start()
    before, _ = tracemalloc.get_traced_memory()
    cycles = 5000
    for _ in range(cycles):
        cycle()
    _, peak = tracemalloc.get_traced_memory()
    gc.collect()
    after, _ = tracemalloc.get_traced_memory()
    tracemalloc.stop()
    logger.info(
        "cycles=%s retained_growth=%.2f B/cycle peak_traced_live=%s B",
        cycles,
        (after - before) / cycles,
        peak,
    )


def main():
    logging.basicConfig(level=logging.INFO, format="%(message)s", stream=sys.stdout)
    logger.info("source root: %s", PROJECT_ROOT_DIR)
    distribution_section()
    orin_section()
    pi_section()
    json_section()
    allocation_section()
    jitter_section()


if __name__ == "__main__":
    main()
