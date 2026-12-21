"""Type declarations for ``diagnostic_msgs.msg``."""

from typing import Final

from std_msgs.msg import Header

class KeyValue:
    key: str
    value: str
    def __init__(self, **kwargs: object) -> None: ...

class DiagnosticStatus:
    OK: Final[bytes]
    WARN: Final[bytes]
    ERROR: Final[bytes]
    STALE: Final[bytes]
    level: bytes
    name: str
    message: str
    hardware_id: str
    values: list[KeyValue]
    def __init__(self, **kwargs: object) -> None: ...

class DiagnosticArray:
    header: Header
    status: list[DiagnosticStatus]
    def __init__(self, **kwargs: object) -> None: ...
