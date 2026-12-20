"""Depth-derived Ground tracker with bounded verification and live reset."""

from __future__ import annotations

import importlib
import math
import time
from collections import deque
from collections.abc import Callable
from dataclasses import dataclass, replace
from statistics import median
from typing import TYPE_CHECKING, TypedDict, cast

import numpy as np

from catbot_sim.camera_calibration import depth_points, rotation

if TYPE_CHECKING:
    from collections.abc import Sequence

    from sensor_msgs.msg import CameraInfo, Image
    from typing_extensions import Unpack


class GroundFilterOverrides(TypedDict, total=False):
    """Optional ``GroundFilterSettings`` field overrides."""

    window: int
    alpha: float
    max_jump: float
    reacquire_samples: int
    reacquire_seconds: float
    reacquire_tolerance_m: float
    reacquire_max_gap_seconds: float
    repeat_window_seconds: float
    repeat_verification_seconds: float
    max_drift_rate_m_s: float


class GroundStatusReport(TypedDict):
    """Ground tracker status published as JSON."""

    state: str
    confidence_percent: float
    correction_cm: float
    ground_world_z: float | None
    error: str
    detail: str
    using_previous_correction: bool
    operator_cmd_overridden: bool
    obstruction_seconds: float
    samples: int
    required_samples: int
    elapsed_seconds: float
    required_seconds: float
    candidate_ground_world_z: float | None


FloorFit = Callable[
    ["np.ndarray", "np.ndarray"],
    tuple["np.ndarray", float, dict[str, float | int]],
]


MIN_GRAVITY_NORM = 1e-6
MIN_CAMERA_HEIGHT_M = 0.08
MAX_CAMERA_HEIGHT_M = 1.5
MIN_REACQUIRE_SAMPLES = 2
MIN_PENDING_CANDIDATES = 2
MAX_CONTRADICTIONS_BEFORE_RESET = 2
MIN_FIT_CONFIDENCE = 0.5
MAX_FIT_RMS_M = 0.015
DEFAULT_OBSTRUCTION_GRACE_SECONDS = 5.0


class GroundReacquiringError(ValueError):
    """A valid plane needs more independent observations before adoption."""


@dataclass(frozen=True)
class GroundPose:
    world_quaternion: Sequence[float]
    world_position: Sequence[float]
    body_position: Sequence[float]


def ground_reference(
    image: Image,
    info: CameraInfo,
    pose: GroundPose,
    gravity_up: Sequence[float] | None = None,
    fit: FloorFit | None = None,
) -> tuple[float, dict[str, float | int]]:
    """Find nearby level floor even when foreground objects dominate depth."""
    world_quaternion = pose.world_quaternion
    world_position = pose.world_position
    body_position = pose.body_position
    if fit is None:
        floor_plane = importlib.import_module("catbot_sim.ground_fit").floor_plane

        fit = cast("FloorFit", floor_plane)

    world_rotation = rotation(world_quaternion)
    world_position = np.asarray(world_position, dtype=float)
    body_position = np.asarray(body_position, dtype=float)
    if (
        world_position.shape != (3,)
        or body_position.shape != (3,)
        or not np.isfinite(world_position).all()
        or not np.isfinite(body_position).all()
    ):
        raise ValueError("Invalid floor reference position")
    up = np.array(
        [0.0, 0.0, 1.0] if gravity_up is None else gravity_up, dtype=float, copy=True
    )
    if (
        up.shape != (3,)
        or not np.isfinite(up).all()
        or np.linalg.norm(up) < MIN_GRAVITY_NORM
    ):
        raise ValueError("Invalid gravity anchor")
    up /= np.linalg.norm(up)
    if up[2] < math.cos(math.radians(10)):
        raise ValueError("Ground tracker requires a gravity-aligned world frame")
    points = depth_points(image, info) @ world_rotation.T + world_position
    points = points[
        (points[:, 2] < world_position[2] - MIN_CAMERA_HEIGHT_M)
        & (points[:, 2] > world_position[2] - MAX_CAMERA_HEIGHT_M)
        & (np.max(np.abs(points[:, :2] - body_position[:2]), axis=1) < 1.0)
    ]
    points = points[:: max(1, math.ceil(len(points) / 4000))]
    normal, offset, quality = fit(points, up)
    camera_height = float(normal @ world_position + offset)
    if not MIN_CAMERA_HEIGHT_M < camera_height < MAX_CAMERA_HEIGHT_M:
        raise ValueError("Detected plane is not plausible ground below the camera")
    quality.update(
        camera_height_m=camera_height,
        tilt_degrees=math.degrees(math.acos(float(np.clip(normal[2], -1, 1)))),
    )
    return float((offset + normal[:2] @ body_position[:2]) / normal[2]), quality


@dataclass(frozen=True)
class GroundFilterSettings:
    window: int = 5
    alpha: float = 0.2
    max_jump: float = 0.05
    reacquire_samples: int = 5
    reacquire_seconds: float = 2.0
    reacquire_tolerance_m: float = 0.01
    reacquire_max_gap_seconds: float = 1.5
    repeat_window_seconds: float = 10.0
    repeat_verification_seconds: float = 4.0
    max_drift_rate_m_s: float = 0.05


_DEFAULT_SETTINGS = GroundFilterSettings()
GROUND_FILTER_DEFAULTS = {
    "ground_filter_window": _DEFAULT_SETTINGS.window,
    "ground_filter_alpha": _DEFAULT_SETTINGS.alpha,
    "ground_max_jump": _DEFAULT_SETTINGS.max_jump,
    "ground_reacquire_samples": _DEFAULT_SETTINGS.reacquire_samples,
    "ground_reacquire_seconds": _DEFAULT_SETTINGS.reacquire_seconds,
    "ground_reacquire_tolerance_m": _DEFAULT_SETTINGS.reacquire_tolerance_m,
    "ground_reacquire_max_gap_seconds": _DEFAULT_SETTINGS.reacquire_max_gap_seconds,
    "ground_repeat_window_seconds": _DEFAULT_SETTINGS.repeat_window_seconds,
    "ground_repeat_verification_seconds": _DEFAULT_SETTINGS.repeat_verification_seconds,
    "ground_obstruction_grace_seconds": DEFAULT_OBSTRUCTION_GRACE_SECONDS,
    "ground_max_drift_rate_m_s": _DEFAULT_SETTINGS.max_drift_rate_m_s,
}


class GroundFilter:
    """Keep usable output while verifying startup/replacement fits separately."""

    def __init__(
        self,
        settings: GroundFilterSettings | None = None,
        **overrides: Unpack[GroundFilterOverrides],
    ) -> None:
        settings = replace(settings or GroundFilterSettings(), **overrides)
        window = settings.window
        alpha = settings.alpha
        max_jump = settings.max_jump
        reacquire_samples = settings.reacquire_samples
        reacquire_seconds = settings.reacquire_seconds
        reacquire_tolerance_m = settings.reacquire_tolerance_m
        reacquire_max_gap_seconds = settings.reacquire_max_gap_seconds
        repeat_window_seconds = settings.repeat_window_seconds
        repeat_verification_seconds = settings.repeat_verification_seconds
        max_drift_rate_m_s = settings.max_drift_rate_m_s
        if (
            type(window) is not int
            or window < 1
            or type(reacquire_samples) is not int
            or reacquire_samples < MIN_REACQUIRE_SAMPLES
            or not 0 < alpha <= 1
            or not all(
                not isinstance(v, bool) and math.isfinite(v) and v > 0
                for v in (
                    max_jump,
                    reacquire_seconds,
                    reacquire_tolerance_m,
                    reacquire_max_gap_seconds,
                    repeat_window_seconds,
                    repeat_verification_seconds,
                    max_drift_rate_m_s,
                )
            )
            or repeat_verification_seconds < reacquire_seconds
        ):
            raise ValueError("Invalid ground filter settings")
        self.values: deque[float] = deque(maxlen=window)
        self.alpha, self.max_jump = alpha, max_jump
        self.height: float | None = None
        self.anchor: float | None = None
        self.confidence = 0.0
        self.reacquire_samples = reacquire_samples
        self.reacquire_seconds = reacquire_seconds
        self.reacquire_tolerance_m = reacquire_tolerance_m
        self.reacquire_max_gap_seconds = reacquire_max_gap_seconds
        self.repeat_window_seconds = repeat_window_seconds
        self.repeat_verification_seconds = repeat_verification_seconds
        self.max_drift_rate = max_drift_rate_m_s
        self.candidates: deque[tuple[float, float]] = deque(maxlen=reacquire_samples)
        self.candidate_started: float | None = None
        self.candidate_anchor: float | None = None
        self.last_observation: float | None = None
        self.last_large_at: float | None = None
        self.required_seconds = reacquire_seconds
        self.resetting = False
        self.reacquired = False
        self.last_correction = 0.0
        self.contradictions = 0

    @property
    def override(self) -> bool:
        return (
            self.height is None
            or self.resetting
            or len(self.candidates) >= MIN_PENDING_CANDIDATES
        )

    def clear_pending(self) -> None:
        self.candidates.clear()
        self.candidate_started = self.candidate_anchor = None

    def reset(self) -> None:
        """Forget evidence, retain the correction feeding the Policy worker."""
        self.clear_pending()
        self.values.clear()
        self.confidence = 0.0
        self.resetting = True
        self.reacquired = False

    def missing(self) -> None:
        self.clear_pending()
        self.confidence = 0.0
        self.contradictions = 0

    def pending_status(self) -> dict[str, float | int | None]:
        elapsed = (
            self.candidates[-1][0] - cast("float", self.candidate_started)
            if self.candidates
            else 0.0
        )
        return {
            "samples": len(self.candidates),
            "required_samples": self.reacquire_samples,
            "elapsed_seconds": elapsed,
            "required_seconds": self.required_seconds,
            "candidate_ground_world_z": -median(v for _, v in self.candidates)
            if self.candidates
            else None,
        }

    def update(
        self,
        height: float,
        quality: dict[str, float | int],
        *,
        now: float | None = None,
    ) -> float | None:
        now = time.monotonic() if now is None else now
        self.reacquired = False
        score = quality.get("confidence", quality["inlier_fraction"])
        if (
            not math.isfinite(now)
            or not math.isfinite(height)
            or not math.isfinite(score)
            or not MIN_FIT_CONFIDENCE <= score <= 1
            or not math.isfinite(quality["rms_m"])
            or not 0 <= quality["rms_m"] <= MAX_FIT_RMS_M
        ):
            self.missing()
            raise ValueError("Low confidence ground fit")
        if self.last_observation is not None and now <= self.last_observation:
            raise GroundReacquiringError("Awaiting a distinct, newer depth frame")
        self.last_observation = now
        shifted = self.height is not None and (
            abs(height - self.height) > self.max_jump
            or abs(height - cast("float", self.anchor)) > self.max_jump
        )
        self.contradictions = self.contradictions + 1 if shifted else 0
        if self.contradictions >= MAX_CONTRADICTIONS_BEFORE_RESET:
            self.resetting = True
        if self.height is None or self.resetting or shifted:
            consistent, _ = self.consensus([*self.candidates, (now, height)])
            if self.candidates and (
                now - self.candidates[-1][0] > self.reacquire_max_gap_seconds
                or not consistent
            ):
                self.clear_pending()
            if not self.candidates:
                self.candidate_started, self.candidate_anchor = now, height
                self.required_seconds = (
                    self.repeat_verification_seconds
                    if self.last_large_at is not None
                    and now - self.last_large_at <= self.repeat_window_seconds
                    else self.reacquire_seconds
                )
            self.candidates.append((now, height))
            if (
                self.height is not None
                and len(self.candidates) >= MIN_PENDING_CANDIDATES
            ):
                self.resetting = True
            elapsed = now - cast("float", self.candidate_started)
            progress = min(
                len(self.candidates) / self.reacquire_samples,
                elapsed / self.required_seconds,
                1.0,
            )
            self.confidence = score * progress
            if (
                len(self.candidates) < self.reacquire_samples
                or elapsed < self.required_seconds
            ):
                raise GroundReacquiringError(
                    "Verifying floor; retaining previous correction"
                    if self.height is not None
                    else "Acquiring first floor"
                )
            _, target = self.consensus(list(self.candidates))
            previous = self.height
            self.last_correction = target - previous if previous is not None else 0.0
            if previous is not None and (
                shifted or abs(target - cast("float", self.anchor)) > self.max_jump
            ):
                self.last_large_at = now
            self.height = self.anchor = target
            self.confidence = score
            self.values.clear()
            self.values.append(target)
            self.clear_pending()
            self.resetting = False
            self.contradictions = 0
            self.reacquired = True
        else:
            self.clear_pending()
            self.values.append(height)
            previous = self.height
            self.height = (1 - self.alpha) * self.height + self.alpha * median(
                self.values
            )
            self.last_correction = self.height - previous
            self.confidence = score
        return self.height

    def consensus(self, samples: list[tuple[float, float]]) -> tuple[bool, float]:
        """Median pairwise slope tolerates ongoing drift without extrapolation."""
        if len(samples) == 1:
            return True, samples[0][1]
        origin = samples[-1][0]
        slopes = [
            (b - a) / (tb - ta)
            for i, (ta, a) in enumerate(samples)
            for tb, b in samples[i + 1 :]
        ]
        slope = median(slopes)
        target = median(value - slope * (stamp - origin) for stamp, value in samples)
        residual = max(
            abs(value - target - slope * (stamp - origin)) for stamp, value in samples
        )
        return abs(
            slope
        ) <= self.max_drift_rate and residual <= self.reacquire_tolerance_m, target


class GroundTracker:
    """Tracking status and obstruction episodes, separate from feedback validity."""

    def __init__(
        self,
        *,
        grace_seconds: float = DEFAULT_OBSTRUCTION_GRACE_SECONDS,
        **settings: Unpack[GroundFilterOverrides],
    ) -> None:
        if not math.isfinite(grace_seconds) or grace_seconds <= 0:
            raise ValueError("Invalid ground obstruction grace period")
        self.filter = GroundFilter(**settings)
        self.grace_seconds = grace_seconds
        self.failure_started: float | None = None
        self.error_reported = False
        self.error = ""
        self.detail = "Acquiring first floor"
        self.events: list[tuple[str, str]] = []

    def reset(self) -> None:
        self.filter.reset()
        self.failure_started: float | None = None
        self.error_reported = False
        self.detail = "Manual reset; verifying fresh floor measurements"
        self.error = ""
        self.events.append(("info", self.detail))

    def unavailable(self, reason: str, now: float) -> None:
        self.filter.missing()
        self.error = reason
        self.detail = reason + (
            "; retaining previous correction" if self.filter.height is not None else ""
        )
        if self.failure_started is None:
            self.failure_started = now
            self.events.append(
                ("warning", "Ground tracker floor unavailable: " + reason)
            )
        if now - self.failure_started >= self.grace_seconds and not self.error_reported:
            self.error_reported = True
            self.filter.reset()
            self.events.append(
                ("error", "Ground tracker obstruction grace period expired: " + reason)
            )

    def observe(
        self, height: float, quality: dict[str, float | int], now: float
    ) -> None:
        try:
            self.filter.update(height, quality, now=now)
        except GroundReacquiringError as error:
            self.detail = str(error)
        except (ValueError, KeyError, TypeError) as error:
            self.unavailable(str(error), now)
            return
        else:
            self.detail = "Tracking floor"
            if self.filter.reacquired:
                self.events.append(
                    ("info", "Ground tracker floor verified; tracking active")
                )
        if self.failure_started is not None:
            self.events.append(("info", "Ground tracker floor visible again"))
        self.failure_started: float | None = None
        self.error_reported = False
        self.error = ""

    def status(self, now: float) -> GroundStatusReport:
        pending = self.filter.resetting or bool(self.filter.candidates)
        pending_status = self.filter.pending_status()
        return {
            "state": "error"
            if self.error_reported
            else "resetting"
            if self.filter.resetting
            else "starting"
            if self.filter.height is None
            else "resetting"
            if pending
            else "active",
            "confidence_percent": round(100 * self.filter.confidence, 1),
            "correction_cm": 100 * self.filter.last_correction,
            "ground_world_z": -self.filter.height
            if self.filter.height is not None
            else None,
            "error": self.error,
            "detail": self.detail,
            "using_previous_correction": self.filter.height is not None
            and (pending or self.failure_started is not None),
            "operator_cmd_overridden": self.filter.override or self.error_reported,
            "obstruction_seconds": max(0.0, now - self.failure_started)
            if self.failure_started is not None
            else 0.0,
            "samples": cast("int", pending_status["samples"]),
            "required_samples": cast("int", pending_status["required_samples"]),
            "elapsed_seconds": cast("float", pending_status["elapsed_seconds"]),
            "required_seconds": cast("float", pending_status["required_seconds"]),
            "candidate_ground_world_z": pending_status["candidate_ground_world_z"],
        }
