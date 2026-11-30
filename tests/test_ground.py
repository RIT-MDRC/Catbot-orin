"""Ground tracker contracts through observations, reset and reported status."""

import pytest
from catbot_sim.ground import GroundTracker

QUALITY = {"inlier_fraction": 0.95, "rms_m": 0.002}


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


def test_small_correction_is_smoothed_and_reported_in_centimeters():
    tracker = GroundTracker(window=1, alpha=0.5)
    observe(tracker, 0.4, (0.0, 0.5, 1.0, 1.5, 2.0))
    corrected = observe(tracker, 0.42, (3.0,))
    # Worked example: halfway from 40 cm to 42 cm is 41 cm, a +1 cm change.
    assert corrected["ground_world_z"] == pytest.approx(-0.41)
    assert corrected["correction_cm"] == pytest.approx(1.0)
    assert corrected["state"] == "active"
    assert not corrected["operator_cmd_overridden"]


@pytest.mark.parametrize("height,floor,correction", [(0.6, -0.6, 20.0), (0.2, -0.2, -20.0)])
def test_verified_shift_replaces_floor_and_reports_signed_correction(tracker, height, floor, correction):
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
    assert verified["confidence_percent"] == 95.0
    assert not verified["operator_cmd_overridden"]
    assert not verified["using_previous_correction"]


def test_repeated_correction_stays_in_verification_for_four_seconds(tracker):
    observe(tracker, 0.6, (3.0, 3.5, 4.0, 4.5, 5.0))
    pending = observe(tracker, 0.8, (6.0, 6.5, 7.0, 7.5, 8.0, 8.5, 9.0, 9.5))
    assert pending["state"] == "resetting"
    assert pending["ground_world_z"] == pytest.approx(-0.6)
    assert pending["operator_cmd_overridden"]
    verified = observe(tracker, 0.8, (10.0,))
    assert verified["state"] == "active"
    assert verified["ground_world_z"] == pytest.approx(-0.8)
    assert not verified["operator_cmd_overridden"]


def test_reset_retains_output_and_duplicate_frames_cannot_complete_it(tracker):
    tracker.reset()
    resetting = tracker.status(3.0)
    assert resetting["state"] == "resetting"
    assert resetting["ground_world_z"] == pytest.approx(-0.4)
    assert resetting["confidence_percent"] == 0
    assert resetting["using_previous_correction"] and resetting["operator_cmd_overridden"]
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


def test_invalid_fit_breaks_confirmation_without_losing_previous_floor(tracker):
    observe(tracker, 0.6, (3.0, 3.5))
    tracker.observe(0.6, {**QUALITY, "rms_m": float("nan")}, 4.0)
    pending = observe(tracker, 0.6, (4.5, 5.0, 5.5, 6.0))
    assert pending["ground_world_z"] == pytest.approx(-0.4)
    assert pending["operator_cmd_overridden"]
    verified = observe(tracker, 0.6, (6.5,))
    assert verified["state"] == "active"
    assert verified["ground_world_z"] == pytest.approx(-0.6)


@pytest.mark.parametrize("height,quality", [
    (float("nan"), QUALITY), (float("inf"), QUALITY),
    (0.6, {**QUALITY, "confidence": 0.49}),
    (0.6, {**QUALITY, "confidence": 1.01}),
    (0.6, {**QUALITY, "confidence": float("nan")}),
    (0.6, {**QUALITY, "confidence": float("inf")}),
    (0.6, {**QUALITY, "rms_m": -0.1}),
    (0.6, {**QUALITY, "rms_m": 0.1}),
    (0.6, {**QUALITY, "rms_m": float("nan")}),
    (0.6, {**QUALITY, "rms_m": float("inf")}),
])
def test_repeated_invalid_observations_cannot_replace_a_verified_floor(tracker, height, quality):
    rejected = observe(tracker, height, (3.0, 3.5, 4.0, 4.5, 5.0), quality)
    assert rejected["ground_world_z"] == pytest.approx(-0.4)
    assert rejected["confidence_percent"] == 0
    assert rejected["using_previous_correction"]
    assert rejected["error"]


@pytest.mark.parametrize("trajectory,expected", [
    ([(2 + i * 0.5, 0.4 + i * 0.004) for i in range(1, 18)], -0.468),
    ([(3 + i * 0.5, 0.6 + i * 0.004) for i in range(5)], -0.616),
], ids=["accumulated-small-corrections", "shift-with-continuing-drift"])
def test_coherent_drift_is_verified_and_recovers_without_lockout(tracker, trajectory, expected):
    inhibited = False
    for stamp, height in trajectory:
        tracker.observe(height, QUALITY, stamp)
        inhibited |= tracker.status(stamp)["operator_cmd_overridden"]
    verified = tracker.status(trajectory[-1][0])
    assert inhibited
    assert verified["state"] == "active"
    assert verified["ground_world_z"] == pytest.approx(expected)
    assert not verified["operator_cmd_overridden"]


def test_obstruction_grace_retains_floor_then_inhibits_until_verified(tracker):
    tracker.unavailable("Floor view obstructed", 3.0)
    warning = tracker.status(3.0)
    assert warning["state"] == "active" and not warning["operator_cmd_overridden"]
    assert warning["confidence_percent"] == 0
    assert warning["obstruction_seconds"] == 0
    assert warning["using_previous_correction"]
    assert warning["error"] == "Floor view obstructed"
    tracker.unavailable("Floor view obstructed", 8.0)
    expired = tracker.status(8.0)
    assert expired["state"] == "error" and expired["operator_cmd_overridden"]
    assert expired["obstruction_seconds"] == 5.0
    assert expired["ground_world_z"] == pytest.approx(-0.4)
    verified = observe(tracker, 0.4, (9.0, 9.5, 10.0, 10.5, 11.0))
    assert verified["state"] == "active" and not verified["operator_cmd_overridden"]
    assert not verified["using_previous_correction"]
    assert verified["obstruction_seconds"] == 0 and verified["error"] == ""


def test_manual_reset_starts_fresh_after_error_even_without_first_floor():
    tracker = GroundTracker()
    tracker.unavailable("No floor visible", 0)
    tracker.unavailable("No floor visible", 5)
    assert tracker.status(5)["state"] == "error"
    tracker.reset()
    reset = tracker.status(5.1)
    assert reset["state"] == "resetting"
    assert reset["error"] == "" and reset["confidence_percent"] == 0
    assert reset["ground_world_z"] is None and reset["operator_cmd_overridden"]


@pytest.mark.parametrize("settings", [
    {"window": 0}, {"alpha": 2}, {"max_jump": float("nan")},
    {"reacquire_samples": 1}, {"repeat_verification_seconds": 1},
])
def test_invalid_settings_are_rejected_at_tracker_construction(settings):
    with pytest.raises(ValueError):
        GroundTracker(**settings)
