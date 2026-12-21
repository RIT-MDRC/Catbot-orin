"""ROS Humble adapter supervising a Python 3.14 simulator over local pipes."""

from __future__ import annotations

import contextlib
import json
import math
import queue
import subprocess
import threading
import time
from typing import IO, TYPE_CHECKING, cast

import rclpy
from catbot_policy.mapping import joint_to_actuator_degrees
from catbot_policy.worker_launch import WorkerLaunchOptions, WorkerLaunchSpec
from catbot_supervisor_orin.process import start_process
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Empty, String

from catbot_interfaces.msg import (
    ActuatorKinematicState,
    ActuatorPositionCommand,
    BodyErrorState,
    BodyKinematicState,
    PolicyFeedback,
)
from catbot_sim.config import BridgeConfig, MappingData, ParameterReader
from catbot_sim.mapping import apply_positions
from catbot_sim.physical import PhysicalInputs
from catbot_sim.visualization import ScenePublisher

if TYPE_CHECKING:
    from catbot_sim.visualization import BodyPose, Scene
from catbot_sim.worker_process import WorkerProcess


class Bridge(WorkerProcess, Node):
    def _apply_config(self, config: BridgeConfig, param: ParameterReader) -> None:
        self.backend = config.backend
        self.managed_policy = bool(param("managed_policy", False))
        self.mapping = cast("MappingData", config.mapping)
        self.names = self.mapping["actuator_names"]
        self.name_indices = {name: i for i, name in enumerate(self.names)}
        self.worker_timeout = config.worker_timeout
        self.visualization_rate = config.visualization_rate
        self.timeout = config.timeout
        self.operator_command_timeout = config.operator_command_timeout
        self.startup_timeout = config.startup_timeout
        self.robot_profile_sha256 = config.description_sha256
        self.geometry = (
            config.description.get("geometry") if config.description else None
        )
        self.model_settings = (
            config.description.get("model") if config.description else None
        )
        self.world_settings = (
            config.description.get("world") if config.description else None
        )
        self.hardware_profile_ready = not self.robot_profile_sha256

    def _worker_spec(self, config: BridgeConfig) -> WorkerLaunchSpec:
        profile_arguments = (
            ["--robot-description", json.dumps(config.description)]
            if config.description
            else []
        )
        return WorkerLaunchSpec.build(
            config.repository,
            config.uv,
            [
                "-m",
                "catbot_rollout.worker",
                "--run-directory",
                str(config.run),
                "--visualization-rate",
                str(config.visualization_rate),
                "--mode",
                config.backend,
                *profile_arguments,
            ],
            WorkerLaunchOptions(
                device=config.device,
                environment=config.environment,
                sync=config.sync,
            ),
        )

    def _init_state(self) -> None:
        self.command = [0.0] * 3
        self.command_received: float | None = None
        self.operator_cmd_overridden = False
        self.effective_command_pub = (
            self.create_publisher(Twist, "/policy/effective_cmd_vel", 1)
            if self.backend == "hardware"
            else None
        )
        self.targets: list[float] | None = None
        self.received: float | None = None
        self.messages: queue.Queue[dict[str, object]] = queue.Queue(maxsize=1)
        self.feedback_overwritten = 0
        self.errors: queue.Queue[Exception] = queue.Queue()
        self.request_started: float | None = None
        self.contract_sent = False
        self.stopping = threading.Event()
        self.lock = threading.Lock()

    def _init_ros_interfaces(self, config: BridgeConfig) -> None:
        self.feedback_pub = self.create_publisher(
            PolicyFeedback,
            "/policy/feedback",
            QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT),
        )
        self.physics_ready_pub = self.create_publisher(
            String,
            "/simulation/physics_ready",
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        self.contract_pub = self.create_publisher(
            String,
            "/policy/contract",
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        if self.backend == "simulation":
            self.create_subscription(
                ActuatorPositionCommand, "/body/control/position", self.position, 1
            )
            self.state_pub = self.create_publisher(
                BodyKinematicState,
                "/body/state/position",
                QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT),
            )
            self.error_pub = self.create_publisher(
                BodyErrorState,
                "/body/state/error",
                QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
            )
            for operation in ("home", "calibrate", "full_calibrate", "clear_errors"):
                self.create_subscription(
                    Empty,
                    "/body/control/script/" + operation,
                    lambda _, name=operation: self.get_logger().warning(
                        f"{name} has no physical effect in simulation; restart "
                        "session to reset"
                    ),
                    1,
                )
        self.backend_pub = self.create_publisher(
            String,
            "/foundation/backend",
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        self.backend_pub.publish(String(data=self.backend))
        self.physical = (
            PhysicalInputs(
                self,
                self.mapping,
                sensors=cast("dict[str, object]", config.description["sensors"])
                if config.description
                else None,
                command_override=self.set_ground_override,
            )
            if self.backend == "hardware"
            else None
        )
        if self.backend == "hardware" and self.robot_profile_sha256:
            self.create_subscription(
                String,
                "/body/description",
                self.hardware_description,
                QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
            )
        self.create_subscription(Twist, "/policy/cmd_vel", self.velocity, 1)
        if self.backend == "hardware":
            self.create_timer(0.05, self.publish_operator_cmd)
        self.visualization = ScenePublisher(self, prefix="robot")
        self.visual_scene: Scene | None = None
        self.visual_poses: list[BodyPose] | None = None
        self.last_visual_sample: float | None = None
        self.create_timer(1 / self.visualization_rate, self.publish_visualization)

    def __init__(self) -> None:
        super().__init__("catbot_sim")

        def param(name: str, default: object) -> object:
            return self.declare_parameter(name, default).value

        read_param = cast("ParameterReader", param)
        config = BridgeConfig.from_parameters(read_param)
        self._apply_config(config, read_param)
        spec = self._worker_spec(config)
        self._init_state()
        self._init_ros_interfaces(config)
        self.process = start_process(
            spec.command,
            stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,
            text=True,
            bufsize=1,
            start_new_session=True,
            env=spec.environment,
        )
        self.thread = threading.Thread(target=self.run_worker, daemon=True)
        self.started = time.monotonic()
        self.last_feedback: float | None = None
        self.sim_steps = 0
        self.simulation_started = False
        self.sim_elapsed = 0.0
        self.metrics_started = self.started
        self.metrics_pub = self.create_publisher(String, "/simulation/metrics", 1)
        self.create_timer(5.0, self.report_metrics)
        self.create_timer(0.002, self.publish)
        self.thread.start()

    def position(self, message: ActuatorPositionCommand) -> None:
        names, values = list(message.actuator_names), list(message.positions_degrees)
        if not names or len(names) != len(values) or len(set(names)) != len(names):
            raise ValueError("Malformed actuator command")
        with self.lock:
            # First target must establish all joints; subsequent commands may be sparse.
            if self.targets is None and set(names) != set(self.names):
                return
            targets = apply_positions(
                self.mapping, self.name_indices, self.targets, names, values
            )
            self.targets, self.received = targets, time.monotonic()

    def hardware_description(self, message: String) -> None:
        self.hardware_profile_ready = message.data == self.robot_profile_sha256
        if not self.hardware_profile_ready:
            self.get_logger().error(
                "Pi and Orin robot profiles differ; feedback is blocked"
            )

    def velocity(self, message: Twist) -> None:
        values = [message.linear.x, message.linear.y, message.angular.z]
        if not all(math.isfinite(v) for v in values):
            raise ValueError("Non-finite velocity command")
        with self.lock:
            self.command = [0.0] * 3 if self.operator_cmd_overridden else values
            self.command_received = time.monotonic()

    def set_ground_override(self, enabled: bool) -> None:
        with self.lock:
            if self.operator_cmd_overridden != enabled:
                self.operator_cmd_overridden = enabled
                # Discard commands on both edges; only the next incoming
                # Operator cmd after release may restore commanded travel.
                self.command = [0.0] * 3
                self.publish_operator_cmd_locked()

    def publish_operator_cmd_locked(self) -> None:
        message = Twist()
        message.linear.x, message.linear.y, message.angular.z = self.command
        if self.effective_command_pub is not None:
            self.effective_command_pub.publish(message)

    def publish_operator_cmd(self) -> None:
        with self.lock:
            if any(self.command) and (
                self.command_received is None
                or time.monotonic() - self.command_received
                > self.operator_command_timeout
            ):
                # The operator command stream stopped: drop the stored
                # command instead of forwarding it forever. Only a new
                # incoming command may restore commanded travel.
                self.command = [0.0] * 3
            self.publish_operator_cmd_locked()

    def latest(self, payload: dict[str, object]) -> None:
        # Keep visualization independently: physics feedback uses a latest-only queue.
        with self.lock:
            if "scene" in payload:
                self.visual_scene = cast("Scene", payload["scene"])
            if "poses" in payload and (
                self.backend == "simulation" or "contract" not in payload
            ):
                self.visual_poses = cast("list[BodyPose]", payload["poses"])
        with contextlib.suppress(queue.Empty):
            self.messages.get_nowait()
            self.feedback_overwritten = getattr(self, "feedback_overwritten", 0) + 1
        self.messages.put_nowait(payload)

    def publish_visualization(self) -> None:
        if (
            self.backend == "hardware"
            and self.physical is not None
            and (
                self.last_visual_sample is None
                or time.monotonic() - self.last_visual_sample > self.physical.timeout
            )
        ):
            return
        with self.lock:
            scene, poses = self.visual_scene, self.visual_poses
        if scene is not None and poses is not None:
            self.visualization.publish(scene, poses)

    def _validate_worker_contract(self, first: dict[str, object]) -> float:
        if "scene" not in first or "poses" not in first:
            raise ValueError(
                "Update the rollout submodule: worker lacks visualization data"
            )
        contract = cast("dict[str, object]", first["contract"])
        if (
            self.robot_profile_sha256
            and contract.get("robot_profile_sha256") != self.robot_profile_sha256
        ):
            raise ValueError(
                "Rollout robot profile mismatch; update the rollout worker"
            )
        if self.robot_profile_sha256 and contract.get("mapping") != self.mapping:
            raise ValueError("Rollout hardware mapping mismatch")
        if self.robot_profile_sha256 and contract.get("geometry") != self.geometry:
            raise ValueError("Rollout limb geometry mismatch")
        if self.robot_profile_sha256 and (
            contract.get("model") != self.model_settings
            or contract.get("world") != self.world_settings
        ):
            raise ValueError("Rollout model configuration mismatch")
        contract["mapping"] = self.mapping
        self.contract = contract
        policy_contract = cast("dict[str, object]", contract["policy_contract"])
        dt = float(cast("float", policy_contract["control_timestep"]))
        if not math.isfinite(dt) or dt <= 0:
            raise ValueError("Invalid simulation timestep")
        return dt

    def _require_fresh_commands(self, received: float) -> None:
        if not self.managed_policy and time.monotonic() - received > self.timeout:
            raise RuntimeError("Policy commands timed out; restart the entire launch")

    def _hardware_step(self, command: list[float]) -> None:
        request = (
            cast("PhysicalInputs", self.physical).snapshot(command)
            if self.hardware_profile_ready
            else None
        )
        if request is not None:
            with self.lock:
                request["command"] = list(self.command)
            preview_only = request.pop("preview_only", False)
            self.request_started = time.monotonic()
            stdin = cast("IO[str]", self.process.stdin)
            stdin.write(json.dumps(request, allow_nan=False) + "\n")
            stdin.flush()
            response = self.read_worker()
            response["sample_time"] = request["sample_time"]
            if preview_only:
                with self.lock:
                    if "poses" in response:
                        self.visual_poses = cast("list[BodyPose]", response["poses"])
                        self.last_visual_sample = cast("float", request["sample_time"])
            else:
                with self.lock:
                    self.last_visual_sample = cast("float", request["sample_time"])
                self.latest(response)
            self.request_started = None

    def _simulation_step(
        self, targets: list[float], received: float, command: list[float], dt: float
    ) -> None:
        self._require_fresh_commands(received)
        request = {"version": 1, "targets": targets, "command": command}
        self.request_started = time.monotonic()
        stdin = cast("IO[str]", self.process.stdin)
        stdin.write(json.dumps(request, allow_nan=False) + "\n")
        stdin.flush()
        response = self.read_worker()
        self.request_started = None
        response["physics_step"] = True
        self.latest(response)
        with self.lock:
            self.sim_steps += 1
            self.sim_elapsed += dt

    def _run_worker_loop(self) -> None:
        first = self.read_worker()
        dt = self._validate_worker_contract(first)
        if self.backend == "simulation":
            self.latest(first)
        else:
            with self.lock:
                self.visual_scene = cast("Scene", first["scene"])
        deadline = time.monotonic()
        while not self.stopping.wait(max(0, deadline - time.monotonic())):
            with self.lock:
                targets, received, command = (
                    self.targets,
                    self.received,
                    list(self.command),
                )
            if self.backend == "hardware":
                self._hardware_step(command)
            elif targets is None:
                # Keep the initial pose until the policy starts responding.
                self.latest({"feedback": first["feedback"]})
            else:
                self._simulation_step(targets, cast("float", received), command, dt)
            # No catch-up bursts if simulation is slower than real time.
            deadline = max(deadline + dt, time.monotonic())

    def run_worker(self) -> None:
        try:
            self._run_worker_loop()
        except (OSError, TypeError, ValueError, KeyError, RuntimeError) as error:
            self.errors.put(error)

    def report_metrics(self) -> None:
        now = time.monotonic()
        elapsed = now - self.metrics_started
        with self.lock:
            steps, simulated = self.sim_steps, self.sim_elapsed
            self.sim_steps, self.sim_elapsed = 0, 0.0
        self.metrics_pub.publish(
            String(
                data=json.dumps(
                    {
                        "backend": self.backend,
                        "feedback_status": "fresh"
                        if self.hardware_profile_ready
                        and self.last_feedback is not None
                        and now - self.last_feedback
                        <= (self.physical.timeout if self.physical else self.timeout)
                        and not getattr(self.physical, "blocked_reason", None)
                        else "waiting_for_fresh_valid_inputs",
                        "feedback_detail": getattr(
                            self.physical, "blocked_reason", None
                        )
                        if self.hardware_profile_ready
                        else "Waiting for matching Pi robot profile on "
                        "/body/description",
                        "contacts": "measured_or_estimated"
                        if self.physical and self.physical.estimate_contacts
                        else "measured"
                        if self.physical
                        else "simulated",
                        "feedback_queue_depth": self.messages.qsize(),
                        "feedback_overwritten": self.feedback_overwritten,
                        "window_seconds": elapsed,
                        "physics_control_hz": steps / elapsed,
                        "real_time_factor": simulated / elapsed,
                        "command_age_ms": None
                        if self.received is None
                        else (now - self.received) * 1000,
                    }
                )
            )
        )
        self.metrics_started = now

    def publish(self) -> None:
        if not self.errors.empty():
            raise RuntimeError(str(self.errors.get_nowait()))
        now = time.monotonic()
        # The first physics step can compile kernels after the startup message.
        # Bound that step by startup_timeout, then use the configured worker budget.
        worker_budget = (
            self.startup_timeout
            if self.backend == "simulation" and not self.simulation_started
            else self.worker_timeout
        )
        if (
            self.request_started is not None
            and now - self.request_started > worker_budget
        ):
            raise RuntimeError(
                "Simulation worker stalled"
                if self.backend == "simulation"
                else "Kinematics worker stalled"
            )
        self.check_startup(now)
        if (
            self.backend == "simulation"
            and (
                self.last_feedback is None
                or (not self.managed_policy and self.received is None)
            )
            and now - self.started > self.startup_timeout
        ):
            raise RuntimeError(
                "Timed out waiting for simulation initialization and policy commands"
            )
        if (
            self.backend == "simulation"
            and self.last_feedback is not None
            and now - self.last_feedback > worker_budget
            and self.messages.empty()
        ):
            raise RuntimeError("Simulation worker stalled")
        if hasattr(self, "contract") and not getattr(self, "contract_sent", False):
            self.contract_pub.publish(String(data=json.dumps(self.contract)))
            self.contract_sent = True
        try:
            payload = self.messages.get_nowait()
        except queue.Empty:
            return
        sample_time = cast("float", payload.get("sample_time", now))
        if self.physical and now - sample_time > self.physical.timeout:
            return
        message = PolicyFeedback()
        message.stamp = self.get_clock().now().to_msg()
        for name, value in cast("dict[str, object]", payload["feedback"]).items():
            setattr(message, name, value)
        self.feedback_pub.publish(message)
        if self.backend == "simulation":
            state = BodyKinematicState()
            state.stamp = message.stamp
            for i, name in enumerate(self.names):
                actuator = ActuatorKinematicState()
                actuator.actuator_name = name
                # Simulation has no physical CAN address or motor readiness.
                actuator.axis_id = i
                actuator.valid = True
                actuator.position_degrees = joint_to_actuator_degrees(
                    message.joint_positions[i],
                    self.mapping["signs"][i],
                    self.mapping["offsets_degrees"][i],
                )
                actuator.velocity_degrees_per_second = joint_to_actuator_degrees(
                    message.joint_velocities[i], self.mapping["signs"][i]
                )
                state.actuators.append(actuator)
            self.state_pub.publish(state)
            errors = BodyErrorState()
            errors.stamp = message.stamp
            self.error_pub.publish(errors)
        self.last_feedback = sample_time
        if self.backend == "simulation" and payload.get("physics_step"):
            if not self.simulation_started:
                self.physics_ready_pub.publish(String(data="ready"))
            self.simulation_started = True

    def close(self) -> None:
        try:
            super().close()
        finally:
            if self.physical is not None:
                self.physical.close()


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = None
    try:
        node = Bridge()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.close()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
