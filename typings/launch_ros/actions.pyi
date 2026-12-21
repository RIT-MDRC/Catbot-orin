"""Type declarations for ``launch_ros.actions``, typed to this repository's use."""

from launch.actions import Shutdown

class Node:
    def __init__(
        self,
        *,
        package: str,
        executable: str,
        output: str = ...,
        on_exit: Shutdown | None = ...,
        parameters: list[dict[str, object]] = ...,
        prefix: str = ...,
    ) -> None: ...
