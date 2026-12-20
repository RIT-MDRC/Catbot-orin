"""Type declarations for ``rclpy.time``."""

from builtin_interfaces.msg import Time as TimeMsg

class Time:
    nanoseconds: int
    @classmethod
    def from_msg(cls, msg: TimeMsg) -> Time: ...
    def to_msg(self) -> TimeMsg: ...
