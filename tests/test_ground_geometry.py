"""Depth/plane estimator behavior through camera and point-cloud interfaces."""

from types import SimpleNamespace

import numpy as np
import pytest
from catbot_sim.ground import GroundPose, ground_reference
from catbot_sim.ground_fit import floor_plane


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
    ("camera_z", "distance"), [(-0.17, 0.43), (-0.37, 0.23), (0.2, 0.8)]
)
def test_camera_motion_recovers_same_world_floor(camera_z, distance):
    height, quality = ground_reference(
        *depth_sample(distance), GroundPose([0, 1, 0, 0], [0.4, 0, camera_z], [0, 0, 0])
    )
    assert height == pytest.approx(0.6, abs=1e-6)
    assert quality["camera_height_m"] == pytest.approx(distance, abs=1e-6)
    # Density clustering can omit isolated image-corner samples.
    assert quality["inlier_fraction"] > 0.95
    assert quality["confidence"] > 0.95
    assert quality["rms_m"] < 1e-6


@pytest.mark.parametrize(
    ("distance", "quaternion"), [(float("nan"), [0, 1, 0, 0]), (0.4, [1, 0, 0, 0])]
)
def test_absent_floor_cannot_supply_reference(distance, quaternion):
    with pytest.raises(
        ValueError,
        match=r"Floor view obstructed|No reliable ground|Need aligned"
        r"|Not enough|plausible ground",
    ):
        ground_reference(
            *depth_sample(distance), GroundPose(quaternion, [0, 0, 0], [0, 0, 0])
        )


def test_visible_floor_survives_dominant_wall_and_people():
    rng = np.random.default_rng(0)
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
    normal, height, quality = floor_plane(np.vstack((wall, people, floor)), [0, 0, 1])
    assert normal == pytest.approx([0, 0, 1])
    assert height == pytest.approx(0.4, abs=0.004)
    assert quality["inlier_fraction"] < 0.4
    assert 0.8 < quality["confidence"] <= 1.0


def test_horizontal_foreground_does_not_replace_visible_lower_floor():
    rng = np.random.default_rng(8)
    floor = np.column_stack((rng.uniform(-0.7, 0.7, (500, 2)), np.full(500, -0.4)))
    obstacle = np.column_stack((rng.uniform(-0.4, 0.4, (1000, 2)), np.full(1000, -0.2)))
    _, height, _ = floor_plane(np.vstack((floor, obstacle)), [0, 0, 1])
    assert height == pytest.approx(0.4)


def test_wall_only_and_narrow_patch_are_not_floor():
    rng = np.random.default_rng(1)
    wall = np.column_stack(
        (np.full(500, 0.6), rng.uniform(-0.4, 0.4, 500), rng.uniform(-0.6, -0.1, 500))
    )
    narrow = np.column_stack(
        (rng.uniform(-0.5, 0.5, 500), rng.uniform(-0.01, 0.01, 500), np.full(500, -0.4))
    )
    for points in (wall, narrow):
        with pytest.raises(ValueError, match="obstructed"):
            floor_plane(points, [0, 0, 1])


@pytest.mark.parametrize("shape", ["long-strip", "small-square", "diagonal-strip"])
def test_insufficient_support_shape_is_obstructed(shape):
    x, y = np.meshgrid(np.linspace(-0.4, 0.4, 41), np.linspace(-0.06, 0.06, 13))
    if shape == "small-square":
        x, y = np.meshgrid(np.linspace(-0.09, 0.09, 21), np.linspace(-0.09, 0.09, 21))
    elif shape == "diagonal-strip":
        # The bounding box is broad, but all support lies along one thin line.
        x, width = np.meshgrid(
            np.linspace(-0.3, 0.3, 41), np.linspace(-0.003, 0.003, 13)
        )
        y = x + width
    points = np.column_stack((x.ravel(), y.ravel(), np.full(x.size, -0.4)))
    with pytest.raises(ValueError, match="obstructed"):
        floor_plane(points, [0, 0, 1])


def test_distant_lower_surface_is_excluded():
    image, info = depth_sample(0.4)
    image.width = image.height = info.width = info.height = 256
    image.step = 1024
    info.p = [50.0, 0.0, 64.0, 0.0, 0.0, 100.0, 128.0, 0.0, 0.0, 0.0, 1.0, 0.0]
    depth = np.full((256, 256), np.nan, dtype="<f4")
    depth[:, 32:96] = 0.4  # Broad nearby floor.
    depth[:, 176:] = 0.6  # Lower floor, entirely more than 1 m from the body.
    image.data = depth.tobytes()
    height, _ = ground_reference(
        image, info, GroundPose([0, 1, 0, 0], [0, 0, 0], [0, 0, 0])
    )
    assert height == pytest.approx(0.4)


def test_disconnected_shoes_do_not_create_broad_floor_support():
    rng = np.random.default_rng(13)
    left = np.column_stack(
        (
            rng.uniform(-0.25, 0.05, 300),
            rng.uniform(-0.25, -0.15, 300),
            np.full(300, -0.2),
        )
    )
    right = left + np.array([0, 0.4, 0])
    with pytest.raises(ValueError, match="obstructed"):
        floor_plane(np.vstack((left, right)), [0, 0, 1])


def test_gravity_anchor_is_not_mutated():
    up = np.array([0.0, 0.0, 9.81])
    up.setflags(write=False)
    height, _ = ground_reference(
        *depth_sample(0.4),
        GroundPose([0, 1, 0, 0], [0, 0, 0], [0, 0, 0]),
        gravity_up=up,
    )
    assert height == pytest.approx(0.4)
    assert up[2] == pytest.approx(9.81, rel=0, abs=0)
