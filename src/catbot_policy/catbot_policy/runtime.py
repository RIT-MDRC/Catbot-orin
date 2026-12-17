"""CPU/CUDA policy inference and state, independent of ROS and simulation packages."""

from __future__ import annotations

import json
import math
import time
import warnings
from typing import TYPE_CHECKING

if TYPE_CHECKING:
    from pathlib import Path

import torch

from catbot_description import default_mapping_path
from catbot_policy.configuration import REQUIRED_SETTINGS, validate_mapping
from catbot_policy.files import sha256_file
from catbot_policy.mapping import joint_to_actuator_degrees
from catbot_policy.protocol import (
    ACTION_NAMES,
    FEEDBACK_FIELDS,
    HARDWARE_CONTRACT_VERSION,
    OBSERVATION_FIELDS,
    SHA256_HEX_LENGTH,
    hardware_values,
    observation_fields,
)

__all__ = ["OBSERVATION_FIELDS"]
ACTUATOR_COUNT = 12
COMMAND_DEADBAND = 0.1


def finite_tensor(
    values: dict, size: int, name: str, *, device: str = "cpu", allow_bool: bool = False
) -> torch.Tensor:
    """Validate a flat numeric vector before it enters inference or mapping."""
    if (
        isinstance(values, (list, tuple))
        and not allow_bool
        and any(isinstance(value, bool) for value in values)
    ):
        msg = f"Invalid boolean in {name}"
        raise ValueError(msg)
    if (
        isinstance(values, torch.Tensor)
        and values.dtype == torch.bool
        and not allow_bool
    ):
        msg = f"Invalid boolean in {name}"
        raise ValueError(msg)
    try:
        result = torch.tensor(values, dtype=torch.float32, device=device)
    except (TypeError, ValueError, RuntimeError, OverflowError) as error:
        msg = f"Invalid {name}"
        raise ValueError(msg) from error
    if result.shape != (size,) or not torch.isfinite(result).all():
        msg = f"{name} must contain {size} finite values"
        raise ValueError(msg)
    return result


class ActuatorMapping:
    """Map model angles to provisional, bounded hardware logical degrees."""

    def __init__(self, path: Path | None = None, device: str = "cpu") -> None:
        if isinstance(path, dict):
            data = path
        else:
            path = path or default_mapping_path()
            data = json.loads(path.read_text())
        self.metadata = data
        self.names = data["actuator_names"]
        validate_mapping(data)
        self.signs = finite_tensor(data["signs"], 12, "signs", device=device)
        self.offsets = finite_tensor(
            data["offsets_degrees"], 12, "offsets_degrees", device=device
        )
        self.minimum = finite_tensor(
            data["minimum_degrees"], 12, "minimum_degrees", device=device
        )
        self.maximum = finite_tensor(
            data["maximum_degrees"], 12, "maximum_degrees", device=device
        )

    def convert(self, radians: torch.Tensor) -> list[float]:
        degrees = joint_to_actuator_degrees(radians, self.signs, self.offsets)
        return degrees.clamp(self.minimum, self.maximum).tolist()


def validate_metadata(
    metadata: dict, *, torch_compatibility: str = "exact"
) -> tuple[dict, dict]:
    """Reject malformed or incompatible metadata with a consistent ValueError."""
    try:
        return _validate_metadata(metadata, torch_compatibility=torch_compatibility)
    except (KeyError, TypeError, IndexError, OverflowError) as error:
        msg = "Malformed policy bundle metadata"
        raise ValueError(msg) from error


def _validate_torch_version(metadata: dict, torch_compatibility: str) -> None:
    version = metadata["torch_version"]
    if not isinstance(version, str) or not version.strip():
        msg = "Invalid policy PyTorch version"
        raise ValueError(msg)
    if version != torch.__version__.split("+")[0]:
        if torch_compatibility == "exact":
            msg = "Policy bundle and runtime PyTorch versions must match"
            raise ValueError(msg)
        warnings.warn(
            f"Policy exported with PyTorch {version}; runtime is {torch.__version__}. "
            "Load compatibility checks the actor interface, not numerical parity. "
            "Validate this bundle on the target before physical operation.",
            RuntimeWarning,
            stacklevel=2,
        )


def _validate_digests(metadata: dict) -> None:
    for key in ("model_sha256", "policy_sha256"):
        digest = metadata[key]
        if not isinstance(digest, str) or len(digest) != SHA256_HEX_LENGTH:
            msg = f"Invalid {key}"
            raise ValueError(msg)
        try:
            int(digest, 16)
        except ValueError as error:
            msg = f"Invalid {key}"
            raise ValueError(msg) from error


def _validate_settings(contract: dict, settings: dict) -> None:
    dt = contract["control_timestep"]
    for name in REQUIRED_SETTINGS:
        value = settings[name]
        if (
            isinstance(value, bool)
            or not isinstance(value, (float, int))
            or not math.isfinite(value)
        ):
            msg = f"Invalid deployment setting: {name}"
            raise ValueError(msg)
    if (
        isinstance(dt, bool)
        or not isinstance(dt, (float, int))
        or not math.isfinite(dt)
        or dt <= 0
        or not 0 <= settings["action_smoothing"] < 1
        or not 0 <= settings["trot_speed"] < settings["bound_speed"]
        or settings["gait_transition_seconds"] <= 0
        or settings["air_time_limit"] <= 0
    ):
        msg = "Invalid policy timing, smoothing, or gait settings"
        raise ValueError(msg)
    # Optional: bundles exported before the startup blend have no key and
    # keep the legacy immediate start (0 steps).
    startup_steps = settings.get("startup_blend_steps", 0)
    if (
        isinstance(startup_steps, bool)
        or not isinstance(startup_steps, int)
        or startup_steps < 0
    ):
        msg = "Invalid deployment setting: startup_blend_steps"
        raise ValueError(msg)


def _validate_metadata(
    metadata: dict, *, torch_compatibility: str = "exact"
) -> tuple[dict, dict]:
    """Reject incompatible interfaces before loading the trusted actor."""
    if type(metadata["schema_version"]) is not int or metadata["schema_version"] != 1:
        msg = "Unsupported policy bundle schema"
        raise ValueError(msg)
    if torch_compatibility not in ("exact", "load"):
        msg = "torch_compatibility must be exact or load"
        raise ValueError(msg)
    _validate_torch_version(metadata, torch_compatibility)
    _validate_digests(metadata)
    contract = metadata["policy_contract"]
    fields = observation_fields(contract)
    expected = {
        "version": contract["version"],
        "observations": [{"name": name, "size": size} for name, size in fields],
        "observation_dimension": sum(size for _, size in fields),
        "actions": ACTION_NAMES,
        "joint_order": ["base_free", *ACTION_NAMES],
        "nq": 19,
        "nv": 18,
        "commands": ["forward_mps", "left_mps", "yaw_radps"],
    }
    # JSON comparison preserves scalar types: true must not alias integer 1.
    if any(
        json.dumps(contract[key], sort_keys=True) != json.dumps(value, sort_keys=True)
        for key, value in expected.items()
    ):
        msg = "Incompatible policy observation/action contract"
        raise ValueError(msg)
    ranges = contract["control_ranges"]
    if not isinstance(ranges, list) or len(ranges) != ACTUATOR_COUNT:
        msg = "Expected 12 actuator control ranges"
        raise ValueError(msg)
    for limits in ranges:
        finite_tensor(limits, 2, "control range")
        if limits[0] > limits[1]:
            msg = "Control ranges must be ordered"
            raise ValueError(msg)
    if any(type(i) is not int for i in contract["locked_channels"]) or contract[
        "locked_channels"
    ] != [i for i, (lo, hi) in enumerate(ranges) if lo == hi]:
        msg = "Locked channels do not match control ranges"
        raise ValueError(msg)
    settings = metadata["settings"]
    _validate_settings(contract, settings)
    return contract, settings


def validate_action(action: object) -> None:
    if (
        not isinstance(action, torch.Tensor)
        or action.shape != (1, 12)
        or not torch.isfinite(action).all()
    ):
        msg = "Policy must return 12 finite actions with shape (1, 12)"
        raise ValueError(msg)


class PolicyRuntime:
    """Assemble observations, publish one command, then advance local history."""

    def _resolve_device(self, device: str) -> object:
        resolved = torch.device(device)
        if resolved.type not in ("cpu", "cuda"):
            msg = "policy_device must be cpu or cuda[:index]"
            raise ValueError(msg)
        if resolved.type == "cuda" and not torch.cuda.is_available():
            msg = (
                "CUDA policy requested but this Python/PyTorch environment has no "
                "usable CUDA. "
                "Install a matching JetPack/Python/PyTorch build in the CUDA "
                "environment, "
                "or launch with orin_device:=cpu (or policy_device:=cpu)."
            )
            raise ValueError(msg)
        return resolved

    def _init_state(self, mapping: object, feedback_timeout: float) -> None:
        self.mapping = ActuatorMapping(mapping, device=self.device)
        self.dt = self.contract["control_timestep"]
        ranges = torch.tensor(
            self.contract["control_ranges"], dtype=torch.float32, device=self.device
        )
        self.center = ranges.mean(dim=1)
        self.half_range = (ranges[:, 1] - ranges[:, 0]) / 2
        self.command = torch.zeros(3, device=self.device)
        self.command_values = (0.0, 0.0, 0.0)
        self.observation_fields = observation_fields(self.contract)
        self.observation_dimension = self.contract["observation_dimension"]
        self.observation_buffer = torch.empty(
            1, self.observation_dimension, device=self.device
        )
        self.observation_slices = {}
        offset = 0
        for name, size in self.observation_fields:
            self.observation_slices[name] = slice(offset, offset + size)
            offset += size
        self.previous_action = torch.zeros(12, device=self.device)
        self.previous_action_delta = torch.zeros(12, device=self.device)
        self.startup_blend_steps = self.settings.get("startup_blend_steps", 0)
        self.startup_action = torch.zeros(12, device=self.device)
        self.startup_step: int | None = None
        self.startup_hold = False
        self.startup_hold_required = False
        self.startup_hold_published = False
        self.gait_phase = 0.0
        self.gait_blend = 0.0
        self.feedback = None
        self.feedback_received = float("-inf")
        self.feedback_timeout = feedback_timeout
        with torch.inference_mode():
            # TorchScript profiles its first call, then lazily compiles the
            # optimized graph on the second. Exercise that graph once more
            # before the worker announces readiness: the first live inference
            # after a forwarded startup hold must not pay compilation latency.
            observation = torch.zeros(1, self.observation_dimension, device=self.device)
            for _ in range(3):
                validate_action(self.actor(observation))
            if self.device.type == "cuda":
                torch.cuda.synchronize(self.device)

    def __init__(
        self,
        bundle: Path,
        mapping: Path | None = None,
        feedback_timeout: float = 0.25,
        device: str = "cpu",
        torch_compatibility: str = "exact",
    ) -> None:
        if not math.isfinite(feedback_timeout) or feedback_timeout <= 0:
            msg = "feedback_timeout must be finite and positive"
            raise ValueError(msg)
        bundle = bundle.expanduser().resolve()
        self.device = self._resolve_device(device)
        self.metadata = json.loads((bundle / "policy.json").read_text())
        try:
            self.contract, self.settings = validate_metadata(
                self.metadata, torch_compatibility=torch_compatibility
            )
        except (KeyError, TypeError, IndexError) as error:
            msg = "Malformed policy bundle metadata"
            raise ValueError(msg) from error
        policy_path = bundle / "policy.pt"
        if sha256_file(policy_path) != self.metadata["policy_sha256"]:
            msg = "Policy checksum does not match metadata"
            raise ValueError(msg)
        torch.set_num_threads(1)
        try:
            self.actor = torch.jit.load(
                str(policy_path), map_location=self.device
            ).eval()
        except RuntimeError as error:
            msg = (
                f"Cannot load policy exported with PyTorch "
                f"{self.metadata['torch_version']} "
                f"using {torch.__version__}; re-export with a compatible PyTorch "
                "runtime "
                "or use the modern CPU environment."
            )
            raise ValueError(msg) from error
        self._init_state(mapping, feedback_timeout)

    def set_command(self, values: object) -> None:
        command = finite_tensor(values, 3, "velocity command")
        self.command_values = tuple(command.tolist())
        self.command.copy_(command)

    def update_feedback(self, values: dict, now: float) -> None:
        # An invalid replacement invalidates the previous sample immediately.
        self.feedback = None
        blocks = {}
        for name, size in FEEDBACK_FIELDS:
            value = values[name]
            blocks[name] = finite_tensor(
                [value] if name == "motion_progress" else value,
                size,
                name,
                device=self.device,
                allow_bool=name in ("previous_contact", "has_stance"),
            )
        if self.contract["version"] == HARDWARE_CONTRACT_VERSION:
            blocks["hardware"] = finite_tensor(
                hardware_values(values.get("hardware")),
                34,
                "hardware",
                device=self.device,
            )
        self.feedback = blocks
        self.feedback_received = now

    def observation(self) -> torch.Tensor:
        if self.feedback is None:
            msg = "No valid feedback"
            raise ValueError(msg)
        for name, value in self.feedback.items():
            self.observation_buffer[0, self.observation_slices[name]].copy_(value)
        for name in ("command", "previous_action", "previous_action_delta"):
            self.observation_buffer[0, self.observation_slices[name]].copy_(
                getattr(self, name)
            )
        for name, value in (
            ("gait_sin", math.sin(2 * math.pi * self.gait_phase)),
            ("gait_cos", math.cos(2 * math.pi * self.gait_phase)),
            ("gait_blend", self.gait_blend),
        ):
            self.observation_buffer[0, self.observation_slices[name]].fill_(value)
        return self.observation_buffer

    def _seed_startup(self) -> None:
        """Seed the startup blend from the measured joint positions.

        The first published targets then reproduce the pose the robot is
        already holding, and step() ramps from there to the policy output
        over startup_blend_steps, mirroring the training-time startup
        transient. Runs once, on the first step with valid feedback.
        """
        positions = self.feedback["joint_positions"]
        span = torch.where(
            self.half_range > 0, self.half_range, torch.ones_like(self.half_range)
        )
        self.startup_action = ((positions - self.center) / span).clamp(-1, 1) * (
            self.half_range > 0
        )
        self.previous_action = self.startup_action.clone()
        self.previous_action_delta = torch.zeros(12, device=self.device)
        self.startup_step = 0

    def _begin_startup_blend(self, action: object) -> None:
        """Explicitly engage the cosine startup blend from a measured pose.

        Hiro's decision: keep training's startup blend (bundles
        may carry startup_blend_steps=25; older bundles without the setting
        default to 0 and blend is a no-op). Engagement is deliberate here,
        not a side effect of removing the activation limiter, and it does
        not delay enable: the first policy step is the measured pose and
        later steps ramp to the smoothed policy action over 25 steps.
        """
        self.startup_action = action.clone()
        self.startup_step = 0 if self.startup_blend_steps > 0 else None

    def require_startup_hold(self) -> None:
        """Require one forwarded measured-pose hold before policy targets."""
        self.startup_hold = True
        self.startup_hold_required = True
        # A hold published for a previous activation must never satisfy
        # this one if the runtime is ever reused across activations.
        self.startup_hold_published = False

    def measured_startup(self) -> tuple:
        from catbot_policy.startup import joint_pose_reason

        positions = self.feedback["joint_positions"]
        targets = (
            joint_to_actuator_degrees(
                positions, self.mapping.signs, self.mapping.offsets
            )
        ).tolist()
        lower = (self.center - self.half_range).tolist()
        upper = (self.center + self.half_range).tolist()
        minimum = self.mapping.minimum.tolist()
        maximum = self.mapping.maximum.tolist()
        for i, name in enumerate(self.mapping.names):
            reason = joint_pose_reason(
                name,
                positions[i].item(),
                targets[i],
                (lower[i], upper[i]),
                (minimum[i], maximum[i]),
            )
            if reason:
                raise ValueError(reason)
        span = torch.where(
            self.half_range > 0, self.half_range, torch.ones_like(self.half_range)
        )
        action = ((positions - self.center) / span) * (self.half_range > 0)
        return action, targets

    def step(self, now: float, publish: object) -> bool:
        """Publish if feedback is fresh; commit history only after successful send."""
        if (
            self.feedback is None
            or not 0 <= now - self.feedback_received <= self.feedback_timeout
        ):
            return False
        if self.startup_hold:
            action, targets = self.measured_startup()
            self.last_inference_seconds = 0.0
            publish(list(self.mapping.names), targets)
            self.previous_action = action
            self.previous_action_delta.zero_()
            self.gait_phase = self.gait_blend = 0.0
            self._begin_startup_blend(action)
            self.startup_hold_published = True
            return True
        if self.startup_hold_required and not self.startup_hold_published:
            msg = "Activation requires a successfully published measured-pose hold"
            raise ValueError(msg)
        # Explicit startup blend: deployed bundles carry startup_blend_steps
        # (for example 25 steps), mirroring training. This is intentionally
        # independent of any policy-side rate limiting; targets are otherwise
        # published exactly as the smoothed policy action demands.
        if self.startup_blend_steps > 0 and self.startup_step is None:
            self._seed_startup()
        with torch.inference_mode():
            observation = self.observation()
            inference_started = time.perf_counter()
            raw_action = self.actor(observation)
            if self.device.type == "cuda":
                torch.cuda.synchronize(self.device)
            self.last_inference_seconds = time.perf_counter() - inference_started
            validate_action(raw_action)
            smoothing = self.settings["action_smoothing"]
            action = smoothing * self.previous_action + (1 - smoothing) * raw_action[
                0
            ].clamp(-1, 1)
            action = action * (self.half_range > 0)
            if (
                self.startup_step is not None
                and self.startup_step < self.startup_blend_steps
            ):
                weight = 0.5 - 0.5 * math.cos(
                    math.pi * self.startup_step / self.startup_blend_steps
                )
                action = torch.lerp(self.startup_action, action, weight)
            targets = self.mapping.convert(self.center + action * self.half_range)
        publish(list(self.mapping.names), targets)
        self.previous_action_delta = action - self.previous_action
        self.previous_action = action
        if (
            self.startup_step is not None
            and self.startup_step < self.startup_blend_steps
        ):
            self.startup_step += 1
        target_blend = min(
            1.0,
            max(
                0.0,
                (abs(self.command_values[0]) - self.settings["trot_speed"])
                / (self.settings["bound_speed"] - self.settings["trot_speed"]),
            ),
        )
        limit = self.dt / self.settings["gait_transition_seconds"]
        self.gait_blend += min(limit, max(-limit, target_blend - self.gait_blend))
        moving = (
            math.hypot(*self.command_values[:2]) > COMMAND_DEADBAND
            or abs(self.command_values[2]) > COMMAND_DEADBAND
        )
        self.gait_phase = (
            self.gait_phase + self.dt * (1.5 + 0.5 * self.gait_blend) * moving
        ) % 1.0
        return True
