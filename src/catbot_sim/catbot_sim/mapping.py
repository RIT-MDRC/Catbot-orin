"""Atomic conversion used by the bridge's actuator command callback."""

import math
from typing import TYPE_CHECKING

from catbot_policy.mapping import actuator_to_joint_radians

if TYPE_CHECKING:
    from catbot_sim.config import MappingData


def apply_positions(
    mapping: "MappingData",
    indices: dict[str, int],
    previous: list[float] | None,
    names: list[str],
    values: list[float],
) -> list[float]:
    targets = list(previous) if previous is not None else [0.0] * 12
    for name, value in zip(names, values, strict=True):
        if name not in indices:
            raise ValueError("Unknown actuator name: " + name)
        i = indices[name]
        if (
            not math.isfinite(value)
            or not mapping["minimum_degrees"][i]
            <= value
            <= mapping["maximum_degrees"][i]
        ):
            raise ValueError("Invalid actuator target")
        targets[i] = actuator_to_joint_radians(
            value, mapping["signs"][i], mapping["offsets_degrees"][i]
        )
    return targets
