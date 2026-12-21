"""Type declarations for ``rclpy.parameter``."""

from typing import Generic, TypeVar

_ValueT = TypeVar("_ValueT")

class Parameter(Generic[_ValueT]):
    name: str
    value: _ValueT
    def __init__(self, name: str, value: _ValueT) -> None: ...
