"""Type declarations for ``rclpy.task``."""

from collections.abc import Callable
from typing import Generic, TypeVar

_ResultT = TypeVar("_ResultT")

class Future(Generic[_ResultT]):
    def done(self) -> bool: ...
    def result(self) -> _ResultT | None: ...
    def add_done_callback(
        self, callback: Callable[[Future[_ResultT]], None]
    ) -> None: ...
