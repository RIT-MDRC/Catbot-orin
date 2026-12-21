"""Type declarations for ``launch.actions``, typed to this repository's use."""

from collections.abc import Callable, Iterable

from launch.launch_description_sources import PythonLaunchDescriptionSource

class DeclareLaunchArgument:
    def __init__(
        self,
        name: str,
        *,
        default_value: str = ...,
        choices: list[str] | None = ...,
        description: str | None = ...,
    ) -> None: ...

class IncludeLaunchDescription:
    def __init__(
        self,
        source: PythonLaunchDescriptionSource,
        *,
        launch_arguments: Iterable[tuple[str, object]] = ...,
    ) -> None: ...

class ExecuteProcess:
    def __init__(
        self,
        *,
        cmd: list[object],
        output: str = ...,
        on_exit: Shutdown | None = ...,
    ) -> None: ...

class OpaqueFunction:
    def __init__(self, *, function: Callable[[object], list[object]]) -> None: ...

class Shutdown:
    def __init__(self) -> None: ...
