"""Type declarations for ``geometry_msgs.msg``."""

from std_msgs.msg import Header

class Vector3:
    x: float
    y: float
    z: float
    def __init__(self, **kwargs: object) -> None: ...

class Point:
    x: float
    y: float
    z: float
    def __init__(self, **kwargs: object) -> None: ...

class Quaternion:
    x: float
    y: float
    z: float
    w: float
    def __init__(self, **kwargs: object) -> None: ...

class Pose:
    position: Point
    orientation: Quaternion
    def __init__(self, **kwargs: object) -> None: ...

class PoseStamped:
    header: Header
    pose: Pose
    def __init__(self, **kwargs: object) -> None: ...

class Twist:
    linear: Vector3
    angular: Vector3
    def __init__(self, **kwargs: object) -> None: ...

class Transform:
    translation: Vector3
    rotation: Quaternion
    def __init__(self, **kwargs: object) -> None: ...

class TransformStamped:
    header: Header
    child_frame_id: str
    transform: Transform
    def __init__(self, **kwargs: object) -> None: ...

class Vector3Stamped:
    header: Header
    vector: Vector3
    def __init__(self, **kwargs: object) -> None: ...
