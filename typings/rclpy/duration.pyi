"""Type declarations for ``rclpy.duration``."""

class Duration:
    nanoseconds: int
    def __init__(self, *, seconds: float = ..., nanoseconds: int = ...) -> None: ...
