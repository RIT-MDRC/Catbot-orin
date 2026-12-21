"""Type declarations for ``builtin_interfaces.msg``."""

class Time:
    sec: int
    nanosec: int
    def __init__(self, **kwargs: object) -> None: ...

class Duration:
    sec: int
    nanosec: int
    def __init__(self, **kwargs: object) -> None: ...
