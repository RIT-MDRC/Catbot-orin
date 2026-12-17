"""Atomic conversion used by the bridge's actuator command callback."""

import math

from catbot_policy.mapping import actuator_to_joint_radians


def apply_positions(
    mapping: dict,
    indices: dict[str, int],
    previous: list | None,
    names: list,
    values: list[float],
) -> list:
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
            msg = "Invalid actuator target"
            raise ValueError(msg)
        targets[i] = actuator_to_joint_radians(
            value, mapping["signs"][i], mapping["offsets_degrees"][i]
        )
    return targets
