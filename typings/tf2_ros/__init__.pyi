"""Type declarations for ``tf2_ros``, typed to this repository's use."""

from geometry_msgs.msg import TransformStamped
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.time import Time

class TransformException(Exception): ...
class ConnectivityException(TransformException): ...
class ExtrapolationException(TransformException): ...
class LookupException(TransformException): ...

class Buffer:
    def lookup_transform(
        self,
        target_frame: str,
        source_frame: str,
        time: Time,
        timeout: Duration = ...,
    ) -> TransformStamped: ...
    def can_transform(
        self, target_frame: str, source_frame: str, time: Time
    ) -> bool: ...

class TransformListener:
    def __init__(self, buffer: Buffer, node: Node) -> None: ...

class TransformBroadcaster:
    def __init__(self, node: Node) -> None: ...
    def sendTransform(
        self, transform: TransformStamped | list[TransformStamped]
    ) -> None: ...

class StaticTransformBroadcaster:
    def __init__(self, node: Node) -> None: ...
    def sendTransform(
        self, transform: TransformStamped | list[TransformStamped]
    ) -> None: ...
