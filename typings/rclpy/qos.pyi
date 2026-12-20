"""Type declarations for ``rclpy.qos``, typed to this repository's use."""

from enum import Enum

class DurabilityPolicy(Enum):
    SYSTEM_DEFAULT = ...
    TRANSIENT_LOCAL = ...
    VOLATILE = ...

class ReliabilityPolicy(Enum):
    SYSTEM_DEFAULT = ...
    RELIABLE = ...
    BEST_EFFORT = ...

class QoSProfile:
    depth: int
    def __init__(
        self,
        *,
        depth: int = ...,
        durability: DurabilityPolicy = ...,
        reliability: ReliabilityPolicy = ...,
    ) -> None: ...

qos_profile_sensor_data: QoSProfile
