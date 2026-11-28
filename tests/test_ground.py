"""Real depth segmentation and recovery behavior, independent of ROS/hardware."""

from types import SimpleNamespace

import numpy as np
import pytest
from catbot_sim.ground import (
    GroundFilter,
    GroundReacquiring,
    GroundTracker,
    ground_reference,
)

QUALITY = {"inlier_fraction": 0.95, "rms_m": 0.002}


def depth_sample(distance):
    header = SimpleNamespace(frame_id="optical")
    image = SimpleNamespace(
        width=128,
        height=128,
        step=512,
        encoding="32FC1",
        is_bigendian=False,
        header=header,
        data=np.full((128, 128), distance, dtype="<f4").tobytes(),
    )
    info = SimpleNamespace(
        width=128,
        height=128,
        header=header,
        p=[100.0, 0.0, 64.0, 0.0, 0.0, 100.0, 64.0, 0.0, 0.0, 0.0, 1.0, 0.0],
    )
    return image, info


def acquire(filter, height=0.4, start=0.0, seconds=2.0):
    for now in np.arange(start, start + seconds + 0.01, 0.5):
        try:
            result = filter.update(height, QUALITY, now=float(now))
        except GroundReacquiring:
            continue
    assert result == pytest.approx(height)
    return start + seconds


@pytest.mark.parametrize(
    "camera_z,distance", [(-0.17, 0.43), (-0.37, 0.23), (0.2, 0.8)]
)
def test_camera_motion_recovers_same_world_floor(camera_z, distance):
    height, quality = ground_reference(
        *depth_sample(distance), [0, 1, 0, 0], [0.4, 0, camera_z], [0, 0, 0]
    )
    assert height == pytest.approx(0.6, abs=1e-6)
    assert quality["camera_height_m"] == pytest.approx(distance, abs=1e-6)
    # Density clustering can omit isolated image-corner samples.
    assert quality["inlier_fraction"] > 0.95
    assert quality["confidence"] > 0.95
    assert quality["rms_m"] < 1e-6


@pytest.mark.parametrize(
    "distance,quaternion", [(float("nan"), [0, 1, 0, 0]), (0.4, [1, 0, 0, 0])]
)
def test_absent_floor_cannot_supply_reference(distance, quaternion):
    with pytest.raises(ValueError):
        ground_reference(*depth_sample(distance), quaternion, [0, 0, 0], [0, 0, 0])


@pytest.mark.parametrize("seed", range(4))
def test_visible_floor_survives_dominant_wall_and_people(monkeypatch, seed):
    from catbot_sim import ground

    rng = np.random.default_rng(seed)
    floor = np.column_stack(
        (rng.uniform(-0.7, 0.7, (600, 2)), rng.normal(-0.4, 0.002, 600))
    )
    wall = np.column_stack(
        (
            np.full(1600, 0.7),
            rng.uniform(-0.8, 0.8, 1600),
            rng.uniform(-0.38, -0.09, 1600),
        )
    )
    people = np.column_stack(
        (rng.uniform(-0.2, 0.3, (700, 2)), rng.uniform(-0.3, -0.09, 700))
    )
    monkeypatch.setattr(
        ground, "depth_points", lambda *_: np.vstack((wall, people, floor))
    )
    height, quality = ground_reference(
        *depth_sample(0.4), [1, 0, 0, 0], [0, 0, 0], [0, 0, 0]
    )
    assert height == pytest.approx(0.4, abs=0.004)
    assert quality["inlier_fraction"] < 0.4
    assert quality["confidence"] > 0.8


def test_horizontal_foreground_does_not_replace_visible_lower_floor(monkeypatch):
    from catbot_sim import ground

    rng = np.random.default_rng(8)
    floor = np.column_stack((rng.uniform(-0.7, 0.7, (500, 2)), np.full(500, -0.4)))
    obstacle = np.column_stack((rng.uniform(-0.4, 0.4, (1000, 2)), np.full(1000, -0.2)))
    monkeypatch.setattr(ground, "depth_points", lambda *_: np.vstack((floor, obstacle)))
    height, _ = ground_reference(*depth_sample(0.4), [1, 0, 0, 0], [0, 0, 0], [0, 0, 0])
    assert height == pytest.approx(0.4)


def test_wall_only_and_narrow_patch_are_not_floor(monkeypatch):
    from catbot_sim import ground

    rng = np.random.default_rng(1)
    wall = np.column_stack(
        (np.full(500, 0.6), rng.uniform(-0.4, 0.4, 500), rng.uniform(-0.6, -0.1, 500))
    )
    narrow = np.column_stack(
        (rng.uniform(-0.5, 0.5, 500), rng.uniform(-0.01, 0.01, 500), np.full(500, -0.4))
    )
    for points in (wall, narrow):
        monkeypatch.setattr(ground, "depth_points", lambda *_, points=points: points)
        with pytest.raises(ValueError, match="obstructed"):
            ground_reference(*depth_sample(0.4), [1, 0, 0, 0], [0, 0, 0], [0, 0, 0])


def test_distant_lower_surface_is_excluded(monkeypatch):
    from catbot_sim import ground

    rng = np.random.default_rng(5)
    floor = np.column_stack((rng.uniform(-0.3, 0.3, (500, 2)), np.full(500, -0.4)))
    distant = floor + [1.5, 0, -0.2]
    monkeypatch.setattr(ground, "depth_points", lambda *_: np.vstack((floor, distant)))
    height, _ = ground_reference(*depth_sample(0.4), [1, 0, 0, 0], [0, 0, 0], [0, 0, 0])
    assert height == pytest.approx(0.4)


def test_disconnected_shoes_do_not_create_broad_floor_support(monkeypatch):
    from catbot_sim import ground

    rng = np.random.default_rng(13)
    left = np.column_stack(
        (
            rng.uniform(-0.25, 0.05, 300),
            rng.uniform(-0.25, -0.15, 300),
            np.full(300, -0.2),
        )
    )
    right = left + [0, 0.4, 0]
    monkeypatch.setattr(ground, "depth_points", lambda *_: np.vstack((left, right)))
    with pytest.raises(ValueError, match="obstructed"):
        ground_reference(*depth_sample(0.4), [1, 0, 0, 0], [0, 0, 0], [0, 0, 0])


def test_gravity_anchor_is_not_mutated():
    up = np.array([0.0, 0.0, 9.81])
    up.setflags(write=False)
    height, _ = ground_reference(
        *depth_sample(0.4), [0, 1, 0, 0], [0, 0, 0], [0, 0, 0], gravity_up=up
    )
    assert height == pytest.approx(0.4)
    assert up[2] == 9.81


def test_large_shift_recovers_without_permanent_rejection():
    filter = GroundFilter()
    acquire(filter)
    with pytest.raises(GroundReacquiring):
        filter.update(0.6, QUALITY, now=3)
    assert filter.height == 0.4 and not filter.override
    with pytest.raises(GroundReacquiring):
        filter.update(0.6, QUALITY, now=3.5)
    assert filter.override
    acquire(filter, 0.6, start=4, seconds=2)
    assert not filter.override
    assert filter.last_large_at is not None


def test_repeat_shift_requires_longer_confirmation():
    filter = GroundFilter()
    acquire(filter)
    acquire(filter, 0.6, start=3)
    for now in np.arange(6, 9, 0.5):
        with pytest.raises(GroundReacquiring):
            filter.update(0.8, QUALITY, now=float(now))
    assert filter.height == 0.6 and filter.override
    assert filter.required_seconds == 4
    for now in (9, 9.5):
        with pytest.raises(GroundReacquiring):
            filter.update(0.8, QUALITY, now=now)
    assert filter.update(0.8, QUALITY, now=10) == 0.8
    assert not filter.override


def test_reset_keeps_output_but_requires_new_consensus():
    filter = GroundFilter()
    acquire(filter)
    filter.reset()
    assert filter.height == 0.4 and filter.override and filter.confidence == 0
    with pytest.raises(GroundReacquiring):
        filter.update(0.4, QUALITY, now=3)
    for _ in range(5):
        with pytest.raises(GroundReacquiring):
            filter.update(0.4, QUALITY, now=3)
    assert len(filter.candidates) == 1
    acquire(filter, start=3.5)
    assert not filter.override


def test_alternating_contradictions_inhibit_travel_without_accepting_plane():
    filter = GroundFilter()
    acquire(filter)
    for i in range(10):
        with pytest.raises(GroundReacquiring):
            filter.update(0.6 if i % 2 else 0.8, QUALITY, now=3 + i * 0.5)
    assert filter.height == 0.4 and filter.override


def test_gaps_and_invalid_fits_cannot_accumulate_confirmation():
    filter = GroundFilter()
    acquire(filter)
    for now in (3.0, 5.0, 7.0, 9.0):
        with pytest.raises(GroundReacquiring):
            filter.update(0.6, QUALITY, now=now)
    assert filter.height == 0.4
    with pytest.raises(ValueError, match="confidence"):
        filter.update(0.6, {**QUALITY, "rms_m": float("nan")}, now=9.5)
    assert not filter.candidates
    assert filter.height == 0.4


def test_many_small_changes_trigger_accumulated_drift_verification_and_recover():
    filter = GroundFilter()
    acquire(filter)
    inhibited = False
    for i in range(1, 20):
        try:
            filter.update(0.4 + i * 0.004, QUALITY, now=2 + i * 0.5)
        except GroundReacquiring:
            inhibited |= filter.override
    assert inhibited
    assert not filter.override
    assert filter.height > 0.45


def test_continuous_drift_can_complete_verification_instead_of_locking_out():
    filter = GroundFilter()
    acquire(filter)
    accepted = False
    for i in range(1, 16):
        now = 2 + i * 0.5
        height = 0.6 + i * 0.004
        try:
            filter.update(height, QUALITY, now=now)
        except GroundReacquiring:
            continue
        if filter.reacquired:
            assert filter.height == pytest.approx(height)
            accepted = True
    assert accepted


def test_obstruction_logs_once_per_transition_and_recovers_automatically():
    tracker = GroundTracker()
    for now in np.arange(0, 2.01, 0.5):
        tracker.observe(0.4, QUALITY, float(now))
    tracker.events.clear()
    for now in (3.0, 4.0, 6.0):
        tracker.unavailable("Floor view obstructed", now)
    assert tracker.status(6)["state"] == "active"
    assert not tracker.status(6)["operator_cmd_overridden"]
    for now in (8.0, 8.5, 9.0):
        tracker.unavailable("Floor view obstructed", now)
    assert [level for level, _ in tracker.events] == ["warning", "error"]
    assert tracker.status(9)["state"] == "error"
    assert tracker.status(9)["operator_cmd_overridden"]
    assert tracker.filter.height == 0.4
    for now in np.arange(10, 12.01, 0.5):
        tracker.observe(0.4, QUALITY, float(now))
    assert tracker.status(12)["state"] == "active"
    assert tracker.status(12)["error"] == ""
    assert not tracker.status(12)["operator_cmd_overridden"]


def test_manual_reset_reports_resetting_after_error_and_before_first_floor():
    tracker = GroundTracker()
    tracker.unavailable("No floor visible", 0)
    tracker.unavailable("No floor visible", 5)
    assert tracker.status(5)["state"] == "error"
    tracker.reset()
    status = tracker.status(5.1)
    assert status["state"] == "resetting"
    assert status["error"] == "" and status["confidence_percent"] == 0
    assert status["operator_cmd_overridden"]


@pytest.mark.parametrize(
    "settings",
    [
        {"window": 0},
        {"alpha": 2},
        {"max_jump": float("nan")},
        {"reacquire_samples": 1},
        {"repeat_verification_seconds": 1},
    ],
)
def test_invalid_configuration_is_rejected(settings):
    with pytest.raises(ValueError):
        GroundFilter(**settings)
