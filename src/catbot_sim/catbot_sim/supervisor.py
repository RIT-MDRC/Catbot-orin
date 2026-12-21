"""Local simulation lifecycle using the physical dashboard's service endpoints.

No Pi, hardware readiness, or controller health is synthesized. This node owns
only the Policy worker and the gate from Policy actions to simulated joints.
"""

import json
import math
import sys
import time
import uuid
from typing import Protocol

import rclpy
from catbot_description.validation import json_list, json_string
from catbot_policy.configuration import POLICY_DEFAULTS
from catbot_supervisor.jobs import STOP_ESCALATION_TIMEOUT, Jobs
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String
from std_srvs.srv import Trigger

from catbot_description import resolve_mapping
from catbot_interfaces.msg import (
    ActuatorPositionCommand,
    OrinHeartbeat,
    PolicyAction,
    PolicyActionAck,
    PolicyReady,
    SupervisorStatus,
)
from catbot_interfaces.srv import GetSupervisorStatus, SupervisorJob
from catbot_sim.mapping import apply_positions

SHA256_HEX_LENGTH = 64


class SuccessResponse(Protocol):
    """Service response carrying success/message (Trigger, SupervisorJob)."""

    success: bool
    message: str


class SimulationSupervisor(Node):
    def __init__(self) -> None:
        super().__init__("simulation_supervisor")
        parameters = {
            name: self.declare_parameter(name, value).value
            for name, value in POLICY_DEFAULTS.items()
            if name != "simulation_mode"
        }
        self.timeout = float(self.declare_parameter("action_timeout", 0.25).value)
        self.startup_timeout = float(parameters["policy_startup_timeout"])
        if not math.isfinite(self.timeout) or self.timeout <= 0:
            raise ValueError("action_timeout must be positive and finite")
        self.mapping, _ = resolve_mapping(
            str(parameters["mapping_file"]),
            str(parameters["robot_profile"]),
            str(parameters["robot_calibration"]),
            str(parameters["robot_description"]),
        )
        self.indices = {
            json_string(name, "actuator_names"): i
            for i, name in enumerate(
                json_list(self.mapping["actuator_names"], "actuator_names")
            )
        }
        self.parameters = parameters
        self.session = ""
        self.sequence = 0
        self.action_at: float | None = None
        self.started_at: float | None = None
        self.physics_ready = False
        self.ready = self.verified = False
        self.bundle_id = ""
        self.mode, self.reason = "holding", "Simulation standby"
        self.fault_reason = ""
        self.jobs = Jobs({"policy": [sys.executable, "-c", "pass"]})
        self.positions = self.create_publisher(
            ActuatorPositionCommand, "/body/control/position", 1
        )
        self.ack = self.create_publisher(
            PolicyActionAck, "/rpi/supervisor/action_ack", 1
        )
        self.heartbeat = self.create_publisher(
            OrinHeartbeat, "/orin/supervisor/heartbeat", 1
        )
        self.status = self.create_publisher(
            SupervisorStatus,
            "/rpi/supervisor/status",
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        self.create_subscription(PolicyAction, "/orin/policy/action", self.action, 1)
        self.create_subscription(
            String,
            "/simulation/physics_ready",
            self.physics_initialized,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        self.create_subscription(
            PolicyReady,
            "/orin/policy/ready",
            self.readiness,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        self.create_service(SupervisorJob, "/orin/supervisor/job", self.job)
        for prefix in ("orin", "rpi"):
            self.create_service(
                GetSupervisorStatus, f"/{prefix}/supervisor/get_status", self.get_status
            )
        for name in ("run", "idle", "policy_stop", "emergency", "recover"):
            self.create_service(Trigger, "/rpi/supervisor/" + name, getattr(self, name))
        self.create_timer(0.02, self.tick)

    def start_policy(self, restart: bool = False) -> None:
        if self.fault_reason:
            raise ValueError(self.fault_reason + "; recover before starting")
        if self.jobs.running("policy") and not restart:
            return
        self.mode, self.reason = "holding", "Preparing Policy worker"
        self.jobs.stop("policy", time.monotonic())
        if not self.jobs.wait_stopped("policy", STOP_ESCALATION_TIMEOUT + 3):
            raise ValueError("Policy worker is still stopping")
        # Every process gets a new session; queued actions/readiness from an old
        # process can never reopen the gate after stop/restart/recovery.
        self.session = uuid.uuid4().hex
        self.sequence = 0
        self.action_at = None
        self.ready = self.verified = False
        self.bundle_id = ""
        parameters = {
            **self.parameters,
            "simulation_mode": True,
            "supervised_actions": True,
            "require_provider_contract": True,
            "provider_contract_topic": "/policy/contract",
            "action_session": self.session,
        }
        command = [sys.executable, "-m", "catbot_policy.node", "--ros-args"]
        for name, value in parameters.items():
            command += ["-p", f"{name}:={json.dumps(value)}"]
        self.jobs.commands["policy"] = command
        self.jobs.start("policy")
        self.started_at = time.monotonic()

    def stop_policy(self) -> None:
        self.mode, self.reason = (
            ("fault", self.fault_reason)
            if self.fault_reason
            else ("holding", "Policy stopped; holding last targets")
        )
        self.session = ""
        self.ready = self.verified = False
        self.jobs.stop("policy", time.monotonic())
        if not self.jobs.wait_stopped("policy", STOP_ESCALATION_TIMEOUT + 3):
            raise ValueError("Policy worker is still stopping")

    def fault(self, reason: str) -> None:
        self.fault_reason = reason
        self.mode, self.reason = "fault", reason

    def readiness(self, message: PolicyReady) -> None:
        if message.session != self.session or not self.jobs.running("policy"):
            return
        self.verified = bool(
            message.verified
            and len(message.bundle_id) == SHA256_HEX_LENGTH
            and all(c in "0123456789abcdef" for c in message.bundle_id)
        )
        self.ready = bool(message.ready and self.verified)
        self.bundle_id = message.bundle_id if self.verified else ""
        if not self.ready and message.detail not in (
            "loading",
            "waiting for provider contract",
        ):
            self.fault(message.detail or "Policy bundle not verified")

    def action(self, message: PolicyAction) -> None:
        if (
            message.session != self.session
            or message.sequence <= self.sequence
            or not self.jobs.running("policy")
        ):
            return
        now = time.monotonic()
        age = (
            self.get_clock().now().nanoseconds
            - (message.stamp.sec * 1_000_000_000 + message.stamp.nanosec)
        ) / 1e9
        fresh = 0 <= age <= self.timeout
        if not fresh and self.mode in ("starting", "running"):
            self.fault("Stale Policy action")
        forwarded = self.ready and fresh and self.mode in ("starting", "running")
        names = list(message.command.actuator_names)
        values = list(message.command.positions_degrees)
        if (
            not names
            or len(set(names)) != len(names)
            or len(names) != len(values)
            or not all(math.isfinite(value) for value in values)
        ):
            self.fault("Malformed Policy action")
            forwarded = False
        if forwarded and set(names) != set(self.indices):
            self.fault("Incomplete Policy action")
            forwarded = False
        if forwarded:
            try:
                apply_positions(self.mapping, self.indices, None, names, values)
            except ValueError as error:
                self.fault(str(error))
                forwarded = False
        if forwarded:
            self.positions.publish(message.command)
            self.mode, self.reason = "running", "Simulation running"
        self.sequence = message.sequence
        if fresh:
            self.action_at = now
        self.ack.publish(
            PolicyActionAck(
                session=message.session, sequence=message.sequence, forwarded=forwarded
            )
        )

    def _job_checked(self, operation: str, response: SupervisorJob.Response) -> None:
        if operation == "clear_errors":
            self.recover(Trigger.Request(), response)
            return
        if operation == "stop":
            self.stop_policy()
        else:  # start or restart; clear_errors returned above
            self.start_policy(restart=operation == "restart")
        response.success, response.message = True, self.reason

    def job(
        self, request: SupervisorJob.Request, response: SupervisorJob.Response
    ) -> SupervisorJob.Response:
        # Request validation is not a fault: a wrong job name or operation
        # is refused without latching fault_reason, matching the physical
        # Orin supervisor. Only operational failures below latch a fault.
        if request.name != "policy":
            response.success, response.message = (
                False,
                "Simulation supports only the policy job",
            )
            return response
        operation = request.operation or ("start" if request.start else "stop")
        if operation not in ("start", "stop", "restart", "clear_errors"):
            response.success, response.message = (
                False,
                "Operation must be start, stop, restart, or clear_errors",
            )
            return response
        try:
            self._job_checked(operation, response)
        except (ValueError, OSError) as error:
            self.fault(str(error))
            response.success, response.message = False, str(error)
        return response

    def run(
        self, request: Trigger.Request, response: Trigger.Response
    ) -> Trigger.Response:
        try:
            if self.mode != "running":
                self.start_policy(restart=True)
                self.mode, self.reason = (
                    "starting",
                    "Waiting for verified Policy action",
                )
            response.success, response.message = True, self.reason
        except (ValueError, OSError) as error:
            self.fault(str(error))
            response.success, response.message = False, str(error)
        return response

    def idle(
        self, request: Trigger.Request, response: Trigger.Response
    ) -> Trigger.Response:
        if not self.fault_reason:
            self.mode, self.reason = "holding", "Paused; holding last targets"
        response.success, response.message = True, self.reason
        return response

    def policy_stop(
        self, request: Trigger.Request, response: SuccessResponse
    ) -> SuccessResponse:
        try:
            self.stop_policy()
            if self.fault_reason:
                self.mode, self.reason = "fault", self.fault_reason
            response.success, response.message = True, self.reason
        except ValueError as error:
            self.fault(str(error))
            response.success, response.message = False, str(error)
        return response

    def emergency(
        self, request: Trigger.Request, response: Trigger.Response
    ) -> Trigger.Response:
        self.fault("Simulation emergency hold; recover before enabling")
        response.success, response.message = True, self.reason
        return response

    def recover(
        self, request: Trigger.Request, response: SuccessResponse
    ) -> SuccessResponse:
        response = self.policy_stop(request, response)
        if response.success:
            self.fault_reason = ""
            self.jobs.errors.pop("policy", None)
            self.mode, self.reason = "holding", "Recovered; explicit run required"
            response.message = self.reason
        return response

    def physics_initialized(self, message: String) -> None:
        if message.data == "ready" and not self.physics_ready:
            self.physics_ready = True
            # The first physics step may compile kernels; begin the normal
            # action deadline only after it has completed.
            if self.mode == "running":
                self.action_at = time.monotonic()

    def tick(self) -> None:
        now = time.monotonic()
        self.jobs.tick(now)
        error = self.jobs.errors.get("policy")
        if error:
            self.fault(error)
        if (
            self.mode == "starting"
            and self.started_at is not None
            and now - self.started_at > self.startup_timeout
        ):
            self.fault("Policy startup timed out")
        if self.mode == "running":
            if self.physics_ready:
                if self.action_at is None or now - self.action_at > self.timeout:
                    self.fault("Policy actions timed out")
            elif (
                self.started_at is not None
                and now - self.started_at > self.startup_timeout
            ):
                self.fault("Initial physics step timed out")
        self.heartbeat.publish(
            OrinHeartbeat(
                stamp=self.get_clock().now().to_msg(),
                session=self.session,
                action_sequence=self.sequence,
                policy_active=bool(
                    self.ready
                    and self.action_at is not None
                    and now - self.action_at <= self.timeout
                    and self.jobs.running("policy")
                ),
                policy_present=not self.jobs.is_stopped("policy"),
                policy_ready=self.ready,
                policy_verified=self.verified,
                bundle_id=self.bundle_id,
                degraded=bool(self.fault_reason),
                reason=self.reason,
                load_error=self.fault_reason,
                # No hardware preflight exists in simulation; never report
                # one as passed. Standby is conveyed by mode/reason instead.
                preflight_passed=False,
                preflight_reason="Local simulation; hardware preflight unavailable",
            )
        )
        self.status.publish(
            SupervisorStatus(
                stamp=self.get_clock().now().to_msg(),
                mode=self.mode,
                reason=self.reason,
                stop_behavior="hold",
                session=self.session,
                action_sequence=self.sequence,
                orin_policy_active=self.jobs.running("policy"),
                orin_policy_ready=self.ready,
                orin_policy_verified=self.verified,
                orin_bundle_id=self.bundle_id,
                hardware_ready=False,
                hardware_readiness_reason="Unavailable in simulation",
                policy_startup_error=self.fault_reason,
            )
        )

    def get_status(
        self,
        request: GetSupervisorStatus.Request,
        response: GetSupervisorStatus.Response,
    ) -> GetSupervisorStatus.Response:
        try:
            jobs = self.jobs.status(request.name)
            response.status_json = json.dumps(
                {
                    "version": 1,
                    "backend": "simulation",
                    "mode": self.mode,
                    "reason": self.reason,
                    "jobs": jobs,
                    "policy": {
                        "ready": self.ready,
                        "verified": self.verified,
                        "bundle_id": self.bundle_id,
                        "error": self.fault_reason,
                    },
                }
            )
            response.success, response.message = True, self.reason
        except ValueError as error:
            response.success, response.message = False, str(error)
        return response

    def destroy_node(self) -> bool:
        self.jobs.close()
        return super().destroy_node()


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = None
    try:
        node = SimulationSupervisor()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
