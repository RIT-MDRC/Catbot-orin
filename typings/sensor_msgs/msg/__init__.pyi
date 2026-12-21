"""Type declarations for ``sensor_msgs.msg``."""

from geometry_msgs.msg import Quaternion, Vector3
from std_msgs.msg import Header

class Image:
    header: Header
    height: int
    width: int
    encoding: str
    is_bigendian: int
    step: int
    data: bytes
    def __init__(self, **kwargs: object) -> None: ...

class Imu:
    header: Header
    orientation: Quaternion
    orientation_covariance: list[float]
    angular_velocity: Vector3
    angular_velocity_covariance: list[float]
    linear_acceleration: Vector3
    linear_acceleration_covariance: list[float]
    def __init__(self, **kwargs: object) -> None: ...

class CameraInfo:
    header: Header
    height: int
    width: int
    distortion_model: str
    d: list[float]
    k: list[float]
    r: list[float]
    p: list[float]
    def __init__(self, **kwargs: object) -> None: ...
