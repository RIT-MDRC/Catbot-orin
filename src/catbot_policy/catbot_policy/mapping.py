"""Joint radians and actuator logical degrees; no transmission or motor math.

These operations accept scalars or tensors. Callers own validation and bounds:
measured feedback must not be clamped, while commanded targets may be bounded.
Use a zero offset for angular velocities.
"""

from __future__ import annotations

import math
from typing import TYPE_CHECKING, TypedDict, overload

if TYPE_CHECKING:
    from torch import Tensor


@overload
def joint_to_actuator_degrees(
    radians: float, sign: float, offset: float = ...
) -> float: ...
@overload
def joint_to_actuator_degrees(
    radians: Tensor, sign: Tensor, offset: Tensor = ...
) -> Tensor: ...
def joint_to_actuator_degrees(
    radians: float | Tensor, sign: float | Tensor, offset: float | Tensor = 0.0
) -> float | Tensor:
    return radians * (180.0 / math.pi) * sign + offset


@overload
def actuator_to_joint_radians(
    degrees: float, sign: float, offset: float = ...
) -> float: ...
@overload
def actuator_to_joint_radians(
    degrees: Tensor, sign: float, offset: float = ...
) -> Tensor: ...
def actuator_to_joint_radians(
    degrees: float | Tensor, sign: float, offset: float = 0.0
) -> float | Tensor:
    return ((degrees - offset) / sign) * (math.pi / 180.0)


class MappingData(TypedDict):
    """Actuator mapping lists produced by ``catbot_description.to_mapping``."""

    actuator_names: list[str]
    signs: list[float]
    offsets_degrees: list[float]
    minimum_degrees: list[float]
    maximum_degrees: list[float]
