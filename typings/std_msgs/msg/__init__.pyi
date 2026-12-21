"""Type declarations for ``std_msgs.msg``."""

from builtin_interfaces.msg import Time

class Header:
    stamp: Time
    frame_id: str
    def __init__(self, **kwargs: object) -> None: ...

class String:
    data: str
    def __init__(self, **kwargs: object) -> None: ...

class Empty:
    def __init__(self, **kwargs: object) -> None: ...

class UInt64:
    data: int
    def __init__(self, **kwargs: object) -> None: ...

class UInt8MultiArray:
    data: bytes
    def __init__(self, **kwargs: object) -> None: ...
