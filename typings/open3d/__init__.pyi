"""Type declarations for ``open3d``, typed to this repository's use."""

import numpy as np

class _Utility:
    class Vector3dVector:
        def __init__(self, points: np.ndarray) -> None: ...

class _Geometry:
    class PointCloud:
        def __init__(self, points: _Utility.Vector3dVector) -> None: ...
        def segment_plane(
            self,
            *,
            distance_threshold: float,
            ransac_n: int,
            num_iterations: int,
            probability: float,
        ) -> tuple[list[float], list[int]]: ...
        def cluster_dbscan(self, *, eps: float, min_points: int) -> list[int]: ...

utility: _Utility
geometry: _Geometry
