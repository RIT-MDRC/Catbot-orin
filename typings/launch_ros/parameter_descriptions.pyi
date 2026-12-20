"""Type declarations for ``launch_ros.parameter_descriptions``."""

class ParameterValue:
    def __init__(self, value: object, *, value_type: type[str]) -> None: ...
