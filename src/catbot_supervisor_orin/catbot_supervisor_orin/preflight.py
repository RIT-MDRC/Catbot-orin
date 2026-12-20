"""Clock offset bounds and a bounded compute probe in the inference environment."""

from __future__ import annotations

import contextlib
import importlib
import json
import math
import os
import signal
import subprocess
import tempfile
from dataclasses import dataclass
from pathlib import Path
from typing import TYPE_CHECKING, Protocol, cast

if TYPE_CHECKING:
    from collections.abc import Callable

    from builtin_interfaces.msg import Time

from catbot_supervisor_orin.process import start_process

# Bounded boot grace shared by the Orin supervisor's Pi lease decisions:
# before the first probe has ever been received, an unseen Pi is waiting,
# not lost, for this long after supervisor start. Job starts stay blocked
# throughout by the waiting readiness/preflight reasons; only the loss
# declaration waits for the grace to expire.
BOOT_GRACE_SECONDS = 15.0


MAX_CLOCK_AGE_SECONDS = 2.0
MAX_CLOCK_STEP_SECONDS = 0.005
CLOCK_WARNING_BOUND_SECONDS = 0.02


def pi_lease_lost(
    received: float | None,
    now: float,
    timeout: float,
    started_at: float,
    grace: float = BOOT_GRACE_SECONDS,
) -> bool:
    """Whether the Pi probe lease counts as lost.

    A probe that has never arrived cannot be lost until the boot grace
    expires; after the first receipt the plain lease applies.
    """
    if received is None:
        return now - started_at > grace
    return not 0 <= now - received <= timeout


def wait_out_refusal(
    probe: Callable[[], str],
    timeout: float,
    *,
    clock: Callable[[], float],
    sleep: Callable[[float], None],
    interval: float = 0.05,
) -> str:
    """Re-check a start-gate refusal probe for a bounded wait.

    Returns "" as soon as the probe clears; otherwise the probe's
    refusal from the final sample at the deadline, so the surfaced
    reason is the same one an instantaneous check would have raised.
    """
    deadline = clock() + timeout
    while True:
        reason = probe()
        if not reason:
            return ""
        if clock() >= deadline:
            return reason
        sleep(interval)


def name_ground_acquisition(
    lifecycle: dict[str, object], ground: dict[str, object]
) -> dict[str, object]:
    """Surface ground acquisition behind an unavailable action stream.

    The hardware bridge withholds policy feedback until the depth
    ground estimate first acquires, so the policy publishes nothing
    and the lifecycle fault reads as a dead stream. When the ground
    tracker is still in first acquisition, name it instead; the fault
    itself, its timing, and the state are unchanged.
    """
    if lifecycle["fault"] != "policy action stream unavailable":
        return lifecycle
    if not ground or not ground.get("enabled") or ground.get("state") != "starting":
        return lifecycle
    age = cast("float | None", ground.get("source_age_seconds"))
    if age is None or not 0 <= age <= MAX_CLOCK_AGE_SECONDS:
        return lifecycle
    detail = ground.get("detail") or "waiting for depth ground reference"
    reason = f"policy action stream unavailable: ground acquiring ({detail})"
    return {**lifecycle, "fault": reason, "detail": reason}


def pi_link_status(
    received: float | None, now: float, timeout: float
) -> dict[str, object]:
    """Report observed supervisor availability without guessing physical power state."""
    age = None if received is None else now - received
    available = age is not None and 0 <= age <= timeout
    return {
        "available": available,
        "state": "connected"
        if available
        else "waiting"
        if received is None
        else "lost",
        "last_probe_age_seconds": age,
        "reason": ""
        if available
        else (
            "Pi unavailable: "
            + (
                "no supervisor probes received"
                if received is None
                else "supervisor connection lost"
            )
            + ". Pi may be powered off, disconnected, or its supervisor stopped. "
            "Power on the Pi and start its supervisor; policy and motion remain "
            "blocked."
        ),
    }


# Bounded policy startup windows. Loading and verifying a bundle and
# starting the inference worker legitimately take seconds, so "not ready"
# and "no action yet" are startup phases, not faults, until these expire.
# Motion stays gated on readiness itself (the Pi's wait_policy_ready step),
# so a generous ready window does not weaken safety; it only keeps the
# degraded signal meaningful.
POLICY_READY_TIMEOUT = 30.0
POLICY_FIRST_ACTION_TIMEOUT = 5.0


@dataclass(frozen=True)
class PolicyLifecycleFacts:
    present: bool
    stopping: bool
    pending: bool
    error: str
    ready: bool
    action_at: float | None
    started_at: float | None
    ready_at: float | None
    now: float
    timeout: float
    ready_timeout: float = POLICY_READY_TIMEOUT
    first_action_timeout: float = POLICY_FIRST_ACTION_TIMEOUT


def policy_lifecycle(facts: PolicyLifecycleFacts) -> dict[str, object]:
    present = facts.present
    stopping = facts.stopping
    pending = facts.pending
    error = facts.error
    ready = facts.ready
    action_at = facts.action_at
    started_at = facts.started_at
    ready_at = facts.ready_at
    now = facts.now
    timeout = facts.timeout
    ready_timeout = facts.ready_timeout
    first_action_timeout = facts.first_action_timeout
    """Derive the one policy lifecycle from job, readiness and stream facts.

    ``state`` is one of stopped, starting, awaiting_action, active,
    stopping, failed. ``active`` is true only when the policy is verified
    ready and its action stream is fresh; ``present`` stays true until the
    process is fully stopped and reaped (a pending restart counts as
    present, so consumers waiting for a stop never see one early).
    ``fault`` is the degraded reason, or "" when the phase is healthy:
    startup phases fault only after their bounded windows expire, while a
    stream that flowed and then stalls faults at the watchdog timeout,
    exactly as before.
    """
    if not present and not pending:
        state = "failed" if error else "stopped"
        return {
            "state": state,
            "active": False,
            "present": False,
            "fault": error,
            "detail": error or "standby",
        }
    if stopping:
        return {
            "state": "stopping",
            "active": False,
            "present": True,
            "fault": error,
            "detail": error or "policy stopping",
        }
    if pending or not ready:
        fault = ""
        if not pending and (started_at is None or now - started_at > ready_timeout):
            fault = "policy not ready"
        return {
            "state": "starting",
            "active": False,
            "present": True,
            "fault": fault,
            "detail": fault or "policy starting",
        }
    if action_at is None:
        fault = ""
        if ready_at is None or now - ready_at > first_action_timeout:
            fault = "policy action stream unavailable"
        return {
            "state": "awaiting_action",
            "active": False,
            "present": True,
            "fault": fault,
            "detail": fault or "policy awaiting first action",
        }
    if not 0 <= now - action_at <= timeout:
        return {
            "state": "awaiting_action",
            "active": False,
            "present": True,
            "fault": "policy action stream unavailable",
            "detail": "policy action stream unavailable",
        }
    return {
        "state": "active",
        "active": True,
        "present": True,
        "fault": "",
        "detail": "policy running",
    }


@dataclass(frozen=True)
class RecordingAutoStartFacts:
    enabled: bool
    suppressed: bool
    active: bool
    policy_active: bool
    lease_lost: bool
    preflight_reason: str
    disk_ready: bool
    attempt_age: float
    interval: float = 10.0


def recording_auto_start_reason(facts: RecordingAutoStartFacts) -> str:
    """Why the MCAP backup recorder is not starting itself, or "" to start.

    The recorder is a backup: it runs whenever the policy does, but an
    operator stop latches it off for the supervisor's lifetime, and the
    disk reserve that stops a running recording also blocks a restart.
    """
    checks = (
        (not facts.enabled, "recording auto-start disabled"),
        (facts.suppressed, "recording stopped by operator"),
        (facts.active, "recording already active"),
        (not facts.policy_active, "policy not running"),
        (facts.lease_lost, "Pi lease lost"),
        (bool(facts.preflight_reason), facts.preflight_reason),
        (not facts.disk_ready, "recording disk reserve reached"),
        (facts.attempt_age < facts.interval, "recording auto-start backing off"),
    )
    for blocked, reason in checks:
        if blocked:
            return reason
    return ""


def seconds(stamp: Time) -> float:
    return stamp.sec + stamp.nanosec * 1e-9


@dataclass(frozen=True)
class ClockExchange:
    identity: int
    origin: float
    received: float
    sent: float
    wall_now: float
    now: float


class ClockMonitor:
    def __init__(
        self, tolerance: float = 0.05, max_age: float = 2.0, max_rtt: float = 0.15
    ) -> None:
        if not all(math.isfinite(v) and v > 0 for v in (tolerance, max_age, max_rtt)):
            raise ValueError("Clock limits must be positive and finite")
        self.tolerance, self.max_age, self.max_rtt = tolerance, max_age, max_rtt
        self.pending: dict[int, tuple[float, float]] = {}
        self.offset: float | None = None
        self.uncertainty: float | None = None
        self.received: float | None = None
        self.reason = "clock exchange unavailable"

    def sent(self, identity: int, wall: float, now: float) -> None:
        self.pending = {
            key: value
            for key, value in self.pending.items()
            if now - value[1] <= self.max_age
        }
        self.pending[identity] = wall, now

    def reply(self, reply: ClockExchange) -> bool:
        identity = reply.identity
        origin = reply.origin
        received = reply.received
        sent = reply.sent
        wall_now = reply.wall_now
        now = reply.now
        previous = self.pending.pop(identity, None)
        if previous is None:
            return False
        start, started_at = previous
        elapsed = now - started_at
        processing = sent - received
        if (
            origin != start
            or not all(math.isfinite(v) for v in (origin, received, sent, wall_now))
            or not 0 <= elapsed <= self.max_rtt
            or processing < 0
            or processing > elapsed + 0.001
            or abs((wall_now - start) - elapsed) > MAX_CLOCK_STEP_SECONDS
        ):
            self.reason = "invalid clock exchange or local clock step"
            self.received = None
            return False
        self.offset = ((received - start) + (sent - wall_now)) / 2
        self.uncertainty = max(0.0, (elapsed - processing) / 2)
        self.received = now
        self.reason = ""
        return True

    def verdict(self, now: float) -> str:
        if self.received is None or not 0 <= now - self.received <= self.max_age:
            return self.reason or "clock exchange stale"
        if (
            self.offset is None
            or self.uncertainty is None
            or abs(self.offset) + self.uncertainty > self.tolerance
        ):
            return "Pi clock skew bound exceeds tolerance"
        return ""

    def status(self, now: float) -> dict[str, object]:
        reason = self.verdict(now)
        bound = (
            abs(self.offset) + self.uncertainty
            if self.offset is not None and self.uncertainty is not None
            else None
        )
        return {
            "offset_seconds": self.offset,
            "uncertainty_seconds": self.uncertainty,
            "bound_seconds": bound,
            "warning": not reason
            and bound is not None
            and bound >= CLOCK_WARNING_BOUND_SECONDS,
            "reason": reason,
        }


def _preflight_project(project: Path, device: str, sync: bool) -> Path:
    """CUDA preflight runs from the prepared cuda subproject, unsynced."""
    if device.startswith("cuda"):
        if sync:
            raise ValueError("CUDA preflight requires its prepared environment")
        return project / "cuda"
    return project


class _WorkerLaunchOptions(Protocol):
    """catbot_policy worker launch options, imported lazily."""


class _WorkerLaunchSpec(Protocol):
    """catbot_policy worker launch spec, imported lazily."""

    command: list[str]
    environment: dict[str, str]

    @staticmethod
    def resolve(
        device: str, project: Path, environment: str, sync: bool | str
    ) -> tuple[str, bool]: ...

    @classmethod
    def build(
        cls,
        project: Path,
        uv: str,
        arguments: list[str],
        options: _WorkerLaunchOptions,
    ) -> _WorkerLaunchSpec: ...


class ComputeProbe:
    """One finite probe. No PyTorch import or blocking wait in the ROS process."""

    def __init__(self, parameters: dict[str, object], timeout: float = 30.0) -> None:
        self.parameters, self.timeout = parameters, timeout
        if not math.isfinite(timeout) or timeout <= 0:
            raise ValueError("Compute probe timeout must be positive and finite")
        self.files = contextlib.ExitStack()
        self.child: subprocess.Popen[bytes] | None = None
        self.output = None
        self.started: float | None = None
        self.available = False
        self.reason = "compute probe pending"

    def _start_probe(self, now: float) -> None:
        p = self.parameters
        # catbot_policy is owned by catbot-orin; only the Orin workspace
        # has it. Import lazily so Pi-side supervisor code and Catbot's
        # standalone tests work without the policy package.
        inference_python = cast(
            "Callable[[str, str], str]",
            importlib.import_module("catbot_policy.configuration").inference_python,
        )
        worker_launch = importlib.import_module("catbot_policy.worker_launch")
        worker_launch_spec = cast(
            "type[_WorkerLaunchSpec]", worker_launch.WorkerLaunchSpec
        )
        worker_launch_options = cast(
            "Callable[..., _WorkerLaunchOptions]", worker_launch.WorkerLaunchOptions
        )

        project = Path(str(p["policy_worker_project"])).expanduser()
        device = str(p["policy_device"])
        environment, sync = worker_launch_spec.resolve(
            device,
            project,
            str(p["policy_worker_environment"]),
            cast("bool | str", p["policy_worker_sync"]),
        )
        project = _preflight_project(project, device, sync)
        spec = worker_launch_spec.build(
            project,
            str(p["policy_uv_executable"]),
            [
                str(
                    Path(str(p["policy_worker_project"])).expanduser() / "run_worker.py"
                ),
                "--preflight",
            ],
            worker_launch_options(
                device=device,
                environment=environment,
                sync=sync,
                python=inference_python(device, str(p["policy_python"])),
            ),
        )
        with tempfile.TemporaryFile() as output:
            # tick() reads this after start() returns; dup keeps it open.
            self.output = self.files.enter_context(
                contextlib.closing(os.fdopen(os.dup(output.fileno()), "w+b"))
            )
        self.child = start_process(
            spec.command,
            env=spec.environment,
            stdin=subprocess.DEVNULL,
            stdout=self.output,
            start_new_session=True,
        )
        self.started = now

    def start(self, now: float) -> None:
        try:
            self._start_probe(now)
        except (ImportError, OSError, ValueError) as error:
            self.reason = str(error)
            self.close()

    def tick(self, now: float) -> None:
        if self.child is None:
            return
        code = self.child.poll()
        if code is None and now - cast("float", self.started) < self.timeout:
            return
        if code is None:
            self.reason = "compute probe timed out"
            self.close()
            return
        if self.output is None:
            raise RuntimeError("Compute probe has no output stream")
        self.output.seek(0)
        raw = self.output.read(131073)
        try:
            result = cast("dict[str, object]", json.loads(raw))
            self.available = (
                code == 0
                and result.get("type") == "preflight"
                and result.get("available") is True
                and result.get("device") == str(self.parameters["policy_device"])
            )
            self.reason = "" if self.available else "compute device unavailable"
        except (ValueError, AttributeError):
            self.reason = "invalid compute probe response"
        self.close()

    def close(self) -> None:
        if self.child is not None:
            with contextlib.suppress(ProcessLookupError):
                os.killpg(self.child.pid, signal.SIGKILL)
            self.child.wait(timeout=3)
            self.child = None
        if self.output is not None:
            self.files.close()
            self.output = None


@dataclass(frozen=True)
class PreflightLimits:
    max_temperature: float
    min_disk: float


def verdict(
    resources: dict[str, object] | None,
    clock: ClockMonitor,
    compute: ComputeProbe,
    now: float,
    limits: PreflightLimits,
) -> str:
    max_temperature = limits.max_temperature
    min_disk = limits.min_disk
    if resources is None:
        return "resource sample unavailable"
    errors = [
        error
        for error in cast("list[str]", resources["errors"])
        if not error.startswith("cpu/memory:")
    ]
    if errors:
        return "; ".join(errors)
    temperature = cast("float | None", resources["temperature_c"])
    if temperature is None or temperature >= max_temperature:
        return "Orin temperature exceeds limit"
    if cast("float", resources["disk_free_bytes"]) < min_disk:
        return "Orin disk space below limit"
    return clock.verdict(now)


def compute_warning(resources: dict[str, object] | None, compute: ComputeProbe) -> str:
    """Report compute probe and CPU telemetry issues without blocking startup."""
    issues = (
        []
        if resources is None
        else [
            error
            for error in cast("list[str]", resources["errors"])
            if error.startswith("cpu/memory:")
        ]
    )
    if not compute.available and compute.reason != "compute probe pending":
        issues.append(compute.reason or "compute device unavailable")
    return "; ".join(issues)
