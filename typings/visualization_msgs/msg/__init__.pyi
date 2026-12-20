"""Type declarations for ``visualization_msgs.msg``."""

from geometry_msgs.msg import Point, Pose, Vector3
from std_msgs.msg import Header

class ColorRGBA:
    r: float
    g: float
    b: float
    a: float
    def __init__(self, **kwargs: object) -> None: ...

class Marker:
    header: Header
    ns: str
    id: int
    type: int
    action: int
    pose: Pose
    scale: Vector3
    color: ColorRGBA
    points: list[Point]
    text: str
    def __init__(self, **kwargs: object) -> None: ...

class MarkerArray:
    markers: list[Marker]
    def __init__(self, **kwargs: object) -> None: ...
