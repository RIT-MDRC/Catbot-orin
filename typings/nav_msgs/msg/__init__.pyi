"""Type declarations for ``nav_msgs.msg``."""

from geometry_msgs.msg import Pose, Twist
from std_msgs.msg import Header

class PoseWithCovariance:
    pose: Pose
    covariance: list[float]
    def __init__(self, **kwargs: object) -> None: ...

class TwistWithCovariance:
    twist: Twist
    covariance: list[float]
    def __init__(self, **kwargs: object) -> None: ...

class Odometry:
    header: Header
    child_frame_id: str
    pose: PoseWithCovariance
    twist: TwistWithCovariance
    def __init__(self, **kwargs: object) -> None: ...
