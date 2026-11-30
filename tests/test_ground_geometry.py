"""Depth/plane estimator behavior through camera and point-cloud interfaces."""

from types import SimpleNamespace

import numpy as np
import pytest
from catbot_sim.ground import ground_reference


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


