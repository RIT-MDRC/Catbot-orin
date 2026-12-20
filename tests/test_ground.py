"""Ground tracker contracts through observations, reset and reported status."""

import pytest
from catbot_sim.ground import (
    DEFAULT_OBSTRUCTION_GRACE_SECONDS,
    GROUND_FILTER_DEFAULTS,
    GroundFilterSettings,
    GroundTracker,
)

QUALITY = {"inlier_fraction": 0.95, "rms_m": 0.002}


def test_ground_filter_defaults_derive_from_settings():
    settings = GroundFilterSettings()
    assert list(GROUND_FILTER_DEFAULTS.items()) == [
        ("ground_filter_window", settings.window),
        ("ground_filter_alpha", settings.alpha),
        ("ground_max_jump", settings.max_jump),
        ("ground_reacquire_samples", settings.reacquire_samples),
        ("ground_reacquire_seconds", settings.reacquire_seconds),
        ("ground_reacquire_tolerance_m", settings.reacquire_tolerance_m),
        ("ground_reacquire_max_gap_seconds", settings.reacquire_max_gap_seconds),
        ("ground_repeat_window_seconds", settings.repeat_window_seconds),
        ("ground_repeat_verification_seconds", settings.repeat_verification_seconds),
        ("ground_obstruction_grace_seconds", DEFAULT_OBSTRUCTION_GRACE_SECONDS),
        ("ground_max_drift_rate_m_s", settings.max_drift_rate_m_s),
    ]
    assert GroundTracker().grace_seconds == DEFAULT_OBSTRUCTION_GRACE_SECONDS


def observe(tracker, height, times, quality=QUALITY):
    for stamp in times:
        tracker.observe(height, quality, stamp)
    return tracker.status(times[-1])


@pytest.fixture
def tracker():
    tracker = GroundTracker()
    ready = observe(tracker, 0.4, (0.0, 0.5, 1.0, 1.5, 2.0))
    assert ready["state"] == "active"
    assert ready["ground_world_z"] == pytest.approx(-0.4)
    return tracker


@pytest.mark.parametrize(
    ("times", "finish"),
    [
        ((0.0, 0.125, 0.25, 0.375, 0.5), (1.0, 2.0)),
        ((0.0, 0.75, 1.5, 2.0), (2.125,)),
    ],
    ids=["enough-frames-too-soon", "enough-time-too-few-frames"],
)
def test_first_floor_requires_both_independent_frames_and_elapsed_time(times, finish):
    tracker = GroundTracker()
    initial = tracker.status(0)
    assert initial["state"] == "starting"
    assert initial["ground_world_z"] is None
    assert initial["confidence_percent"] == 0
    pending = observe(tracker, 0.4, times)
    assert pending["state"] == "starting"
    assert pending["ground_world_z"] is None
    assert pending["operator_cmd_overridden"]
    assert 0 < pending["confidence_percent"] < 95
    verified = observe(tracker, 0.4, finish)
    assert verified["state"] == "active"
    assert verified["ground_world_z"] == pytest.approx(-0.4)
    assert not verified["operator_cmd_overridden"]


def test_small_correction_is_smoothed_and_reported_in_centimeters():
    tracker = GroundTracker(window=1, alpha=0.5)
    observe(tracker, 0.4, (0.0, 0.5, 1.0, 1.5, 2.0))
    corrected = observe(tracker, 0.42, (3.0,))
    # Worked example: halfway from 40 cm to 42 cm is 41 cm, a +1 cm change.
    assert corrected["ground_world_z"] == pytest.approx(-0.41)
    assert corrected["correction_cm"] == pytest.approx(1.0)
    assert corrected["state"] == "active"
    assert not corrected["operator_cmd_overridden"]


@pytest.mark.parametrize(
    ("score", "rms"), [(0.5, 0.002), (1.0, 0.002), (0.95, 0.0), (0.95, 0.015)]
)
def test_valid_fit_quality_boundaries_can_acquire_floor(score, rms):
    tracker = GroundTracker()
    result = observe(
        tracker,
        0.4,
        (0.0, 0.5, 1.0, 1.5, 2.0),
        {"inlier_fraction": score, "rms_m": rms},
    )
    assert result["state"] == "active"
    assert result["ground_world_z"] == pytest.approx(-0.4)


def test_smallest_confirmation_configuration_acquires_and_applies_full_correction():
    tracker = GroundTracker(
        reacquire_samples=2,
        reacquire_seconds=0.125,
        repeat_verification_seconds=0.125,
        alpha=1.0,
        window=1,
        grace_seconds=0.5,
    )
    ready = observe(tracker, 0.5, (0.0, 0.125))
    assert ready["state"] == "active"
    assert ready["correction_cm"] == 0
    corrected = observe(tracker, 0.51, (0.25,))
    assert corrected["ground_world_z"] == pytest.approx(-0.51)
    assert corrected["correction_cm"] == pytest.approx(1.0)


def test_correction_at_jump_limit_is_smoothed_without_verification():
    tracker = GroundTracker(max_jump=0.125, window=1, alpha=0.5)
    observe(tracker, 0.5, (0.0, 0.5, 1.0, 1.5, 2.0))
    result = observe(tracker, 0.625, (3.0,))
    assert result["state"] == "active"
    assert not result["operator_cmd_overridden"]
    assert result["ground_world_z"] == pytest.approx(-0.5625)


@pytest.mark.parametrize(
    ("height", "floor", "correction"), [(0.6, -0.6, 20.0), (0.2, -0.2, -20.0)]
)
def test_verified_shift_replaces_floor_and_reports_signed_correction(
    tracker, height, floor, correction
):
    first = observe(tracker, height, (3.0,))
    assert first["ground_world_z"] == pytest.approx(-0.4)
    assert not first["operator_cmd_overridden"]
    confirming = observe(tracker, height, (3.5, 4.0, 4.5))
    assert confirming["operator_cmd_overridden"]
    assert confirming["using_previous_correction"]
    assert confirming["ground_world_z"] == pytest.approx(-0.4)
    verified = observe(tracker, height, (5.0,))
    assert verified["state"] == "active"
    assert verified["ground_world_z"] == pytest.approx(floor)
    assert verified["correction_cm"] == pytest.approx(correction)
    assert verified["confidence_percent"] == pytest.approx(95.0, rel=0, abs=0)
    assert not verified["operator_cmd_overridden"]
    assert not verified["using_previous_correction"]


@pytest.mark.parametrize(
    ("start", "seconds"),
    [(6.0, 4.0), (15.0, 4.0), (15.125, 2.0)],
    ids=["recent", "at-repeat-window", "after-repeat-window"],
)
def test_repeated_corrections_require_longer_verification_until_window_expires(
    tracker, start, seconds
):
    observe(tracker, 0.6, (3.0, 3.5, 4.0, 4.5, 5.0))
    pending = observe(
        tracker, 0.8, tuple(start + i * 0.5 for i in range(int(seconds * 2)))
    )
    assert pending["state"] == "resetting"
    assert pending["ground_world_z"] == pytest.approx(-0.6)
    assert pending["operator_cmd_overridden"]
    verified = observe(tracker, 0.8, (start + seconds,))
    assert verified["state"] == "active"
    assert verified["ground_world_z"] == pytest.approx(-0.8)
    assert not verified["operator_cmd_overridden"]


def test_reset_retains_output_and_duplicate_frames_cannot_complete_it(tracker):
    tracker.reset()
    resetting = tracker.status(3.0)
    assert resetting["state"] == "resetting"
    assert resetting["ground_world_z"] == pytest.approx(-0.4)
    assert resetting["confidence_percent"] == 0
    assert resetting["using_previous_correction"]
    assert resetting["operator_cmd_overridden"]
    observe(tracker, 0.4, (3.0, 3.0, 3.0, 3.0, 3.0))
    not_enough_frames = observe(tracker, 0.4, (4.0, 5.0))
    assert not_enough_frames["state"] == "resetting"
    verified = observe(tracker, 0.4, (5.5, 6.0))
    assert verified["state"] == "active"
    assert not verified["operator_cmd_overridden"]


def test_alternating_contradictions_retain_floor_and_inhibit_travel(tracker):
    for index in range(10):
        tracker.observe(0.6 if index % 2 else 0.8, QUALITY, 3 + index * 0.5)
    pending = tracker.status(7.5)
    assert pending["ground_world_z"] == pytest.approx(-0.4)
    assert pending["state"] == "resetting"
    assert pending["operator_cmd_overridden"]


def test_gaps_require_a_new_continuous_confirmation_sequence(tracker):
    gaps = observe(tracker, 0.6, (3.0, 5.0, 7.0, 9.0))
    assert gaps["ground_world_z"] == pytest.approx(-0.4)
    recovered = observe(tracker, 0.6, (9.5, 10.0, 10.5, 11.0))
    assert recovered["state"] == "active"
    assert recovered["ground_world_z"] == pytest.approx(-0.6)


def test_frame_at_maximum_allowed_gap_still_completes_confirmation(tracker):
    verified = observe(tracker, 0.6, (3.0, 3.125, 3.25, 3.5, 5.0))
    assert verified["state"] == "active"
    assert verified["ground_world_z"] == pytest.approx(-0.6)


def test_invalid_fit_breaks_confirmation_without_losing_previous_floor(tracker):
    observe(tracker, 0.6, (3.0, 3.5))
    tracker.observe(0.6, {**QUALITY, "rms_m": float("nan")}, 4.0)
    pending = observe(tracker, 0.6, (4.5, 5.0, 5.5, 6.0))
    assert pending["ground_world_z"] == pytest.approx(-0.4)
    assert pending["operator_cmd_overridden"]
    verified = observe(tracker, 0.6, (6.5,))
    assert verified["state"] == "active"
    assert verified["ground_world_z"] == pytest.approx(-0.6)


@pytest.mark.parametrize(
    ("height", "quality"),
    [
        (float("nan"), QUALITY),
        (float("inf"), QUALITY),
        (0.6, {**QUALITY, "confidence": 0.49}),
        (0.6, {**QUALITY, "confidence": 1.01}),
        (0.6, {**QUALITY, "confidence": float("nan")}),
        (0.6, {**QUALITY, "confidence": float("inf")}),
        (0.6, {**QUALITY, "rms_m": -0.1}),
        (0.6, {**QUALITY, "rms_m": 0.1}),
        (0.6, {**QUALITY, "rms_m": float("nan")}),
        (0.6, {**QUALITY, "rms_m": float("inf")}),
    ],
)
def test_repeated_invalid_observations_cannot_replace_a_verified_floor(
    tracker, height, quality
):
    rejected = observe(tracker, height, (3.0, 3.5, 4.0, 4.5, 5.0), quality)
    assert rejected["ground_world_z"] == pytest.approx(-0.4)
    assert rejected["confidence_percent"] == 0
    assert rejected["using_previous_correction"]
    assert rejected["error"]


@pytest.mark.parametrize(
    ("trajectory", "expected"),
    [
        ([(2 + i * 0.5, 0.4 + i * 0.004) for i in range(1, 18)], -0.468),
        ([(3 + i * 0.5, 0.6 + i * 0.004) for i in range(5)], -0.616),
    ],
    ids=["accumulated-small-corrections", "shift-with-continuing-drift"],
)
def test_coherent_drift_is_verified_and_recovers_without_lockout(
    tracker, trajectory, expected
):
    inhibited = False
    for stamp, height in trajectory:
        tracker.observe(height, QUALITY, stamp)
        inhibited |= tracker.status(stamp)["operator_cmd_overridden"]
    verified = tracker.status(trajectory[-1][0])
    assert inhibited
    assert verified["state"] == "active"
    assert verified["ground_world_z"] == pytest.approx(expected)
    assert not verified["operator_cmd_overridden"]


@pytest.mark.parametrize(
    ("heights", "expected_state", "expected_floor"),
    [
        ((0.75, 0.8125, 0.875, 0.9375, 1.0), "active", -1.0),
        ((0.75, 0.875, 1.0, 1.125, 1.25), "resetting", -0.4),
    ],
    ids=["maximum-drift-rate", "excessive-drift-rate"],
)
def test_drift_verification_requires_rate_within_configured_limit(
    heights, expected_state, expected_floor
):
    tracker = GroundTracker(max_drift_rate_m_s=0.125)
    observe(tracker, 0.4, (0.0, 0.5, 1.0, 1.5, 2.0))
    for stamp, height in zip((3.0, 3.5, 4.0, 4.5, 5.0), heights, strict=False):
        tracker.observe(height, QUALITY, stamp)
    result = tracker.status(5.0)
    assert result["state"] == expected_state
    assert result["ground_world_z"] == pytest.approx(expected_floor)
    assert result["operator_cmd_overridden"] == (expected_state == "resetting")


@pytest.mark.parametrize(
    ("middle", "state", "floor"),
    [(0.78125, "active", -0.75), (0.8125, "resetting", -0.4)],
)
def test_verification_tolerates_bounded_noise_but_rejects_inconsistent_planes(
    middle, state, floor
):
    tracker = GroundTracker(reacquire_tolerance_m=0.03125)
    observe(tracker, 0.4, (0.0, 0.5, 1.0, 1.5, 2.0))
    for stamp, height in zip(
        (3.0, 3.5, 4.0, 4.5, 5.0), (0.75, 0.75, middle, 0.75, 0.75), strict=False
    ):
        tracker.observe(height, QUALITY, stamp)
    result = tracker.status(5.0)
    assert result["state"] == state
    assert result["ground_world_z"] == pytest.approx(floor)


def test_obstruction_grace_retains_floor_then_inhibits_until_verified(tracker):
    tracker.unavailable("Floor view obstructed", 3.0)
    warning = tracker.status(3.0)
    assert warning["state"] == "active"
    assert not warning["operator_cmd_overridden"]
    assert warning["confidence_percent"] == 0
    assert warning["obstruction_seconds"] == 0
    assert warning["using_previous_correction"]
    assert warning["error"] == "Floor view obstructed"
    tracker.unavailable("Floor view obstructed", 8.0)
    expired = tracker.status(8.0)
    assert expired["state"] == "error"
    assert expired["operator_cmd_overridden"]
    assert expired["obstruction_seconds"] == pytest.approx(5.0, rel=0, abs=0)
    assert expired["ground_world_z"] == pytest.approx(-0.4)
    verified = observe(tracker, 0.4, (9.0, 9.5, 10.0, 10.5, 11.0))
    assert verified["state"] == "active"
    assert not verified["operator_cmd_overridden"]
    assert not verified["using_previous_correction"]
    assert verified["obstruction_seconds"] == 0
    assert len(verified["error"]) == 0


def test_manual_reset_starts_fresh_after_error_even_without_first_floor():
    tracker = GroundTracker()
    tracker.unavailable("No floor visible", 0)
    tracker.unavailable("No floor visible", 5)
    assert tracker.status(5)["state"] == "error"
    tracker.reset()
    reset = tracker.status(5.1)
    assert reset["state"] == "resetting"
    assert len(reset["error"]) == 0
    assert reset["confidence_percent"] == 0
    assert reset["ground_world_z"] is None
    assert reset["operator_cmd_overridden"]


@pytest.mark.parametrize(
    "settings",
    [
        {"window": 0},
        {"alpha": 2},
        {"max_jump": float("nan")},
        {"reacquire_samples": 1},
        {"repeat_verification_seconds": 1},
        {"alpha": 0},
        {"max_jump": 0},
        {"max_jump": True},
        {"grace_seconds": 0},
        {"grace_seconds": -1},
        {"grace_seconds": float("inf")},
        {"grace_seconds": float("nan")},
    ],
)
def test_invalid_settings_are_rejected_at_tracker_construction(settings):
    with pytest.raises(ValueError, match=r"Invalid ground"):
        GroundTracker(**settings)
