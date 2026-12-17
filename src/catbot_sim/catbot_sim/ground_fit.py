"""Open3D candidates selected for a broad, nearby floor.

Imported only by the depth worker: library startup and segmentation must never
delay control feedback. Camera calibration keeps its separate stationary fit.
"""

import math

import numpy as np
import open3d as o3d


def floor_plane(points, up):
    """Search multiple planes so the largest wall cannot hide visible floor."""
    points = np.asarray(points, dtype=float)
    points = points[:: max(1, math.ceil(len(points) / 4000))]
    if len(points) < 100:
        msg = "Floor view obstructed or insufficient valid floor depth"
        raise ValueError(msg)
    remaining = points
    candidates = []
    for _ in range(8):
        if len(remaining) < 100:
            break
        cloud = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(remaining))
        coefficients, indices = cloud.segment_plane(
            distance_threshold=0.012,
            ransac_n=3,
            num_iterations=500,
            probability=0.999,
        )
        if len(indices) < 100:
            break
        patch = remaining[indices]
        keep = np.ones(len(remaining), dtype=bool)
        keep[indices] = False
        remaining = remaining[keep]
        normal = np.asarray(coefficients[:3])
        if normal @ up < 0:
            normal = -normal
        if normal @ up < math.cos(math.radians(10)):
            continue
        # Refit only the selected patch against gravity. Foreground clutter
        # does not enter the floor residual or require a whole-scene majority.
        offset = -float(np.median(patch @ up))
        patch = patch[np.abs(patch @ up + offset) < 0.012]
        if len(patch) < 100:
            continue
        # Disconnected shoes must not manufacture area across the gap between
        # them. Measure support on one connected surface patch.
        labels = np.asarray(
            o3d.geometry.PointCloud(o3d.utility.Vector3dVector(patch)).cluster_dbscan(
                eps=0.08, min_points=5
            )
        )
        groups, counts = np.unique(labels[labels >= 0], return_counts=True)
        if not len(groups):
            continue
        patch = patch[labels == groups[np.argmax(counts)]]
        if len(patch) < 100:
            continue
        offset = -float(np.median(patch @ up))
        centered = patch - patch.mean(axis=0)
        variance = np.linalg.eigvalsh(centered.T @ centered / len(patch))
        extent = np.ptp(patch[:, :2], axis=0)
        if variance[1] < 0.03**2 or np.min(extent) < 0.15 or np.prod(extent) < 0.04:
            continue
        rms = float(np.sqrt(np.mean((patch @ up + offset) ** 2)))
        if rms > 0.015:
            continue
        # A support/fit score, not a probability of correctness. Independent
        # of foreground points that do not belong to the selected floor patch.
        confidence = min(1.0, len(patch) / 200) * math.exp(-((rms / 0.015) ** 2))
        candidates.append(
            (
                offset,
                {
                    "inlier_fraction": len(patch) / len(points),
                    "inlier_count": len(patch),
                    "rms_m": rms,
                    "confidence": confidence,
                },
            )
        )
    if not candidates:
        msg = "Floor view obstructed: no broad gravity-aligned floor patch"
        raise ValueError(msg)
    # Shoes/furniture cannot replace a visible lower floor.
    offset, quality = max(candidates, key=lambda candidate: candidate[0])
    return np.array(up, copy=True), offset, quality
