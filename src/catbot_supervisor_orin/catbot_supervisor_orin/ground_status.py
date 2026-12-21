"""Ground tracker reporting, independent of the Pi's link/fault verdict."""

import json
import math
from typing import cast

MAX_STATUS_AGE_SECONDS = 2.0


def _validate_ground_value(value: object) -> None:
    """Raise ValueError unless value is a well-formed tracker report."""
    if not isinstance(value, dict) or value.get("state") not in (
        "active",
        "starting",
        "resetting",
        "error",
    ):
        raise ValueError("Invalid Ground tracker state")
    for key, low, high in (
        ("confidence_percent", 0, 100),
        ("correction_cm", -math.inf, math.inf),
    ):
        number = value.get(key)
        if (
            isinstance(number, bool)
            or not isinstance(number, (int, float))
            or not math.isfinite(number)
            or not low <= number <= high
        ):
            raise ValueError("Invalid Ground tracker " + key)
    if any(not isinstance(value.get(key, ""), str) for key in ("error", "detail")):
        raise ValueError("Invalid Ground tracker error/detail")
    if any(
        type(value.get(key, False)) is not bool
        for key in ("using_previous_correction", "operator_cmd_overridden")
    ):
        raise ValueError("Invalid Ground tracker override/correction flags")
    duration = value.get("obstruction_seconds", 0.0)
    if (
        isinstance(duration, bool)
        or not isinstance(duration, (int, float))
        or not math.isfinite(duration)
        or duration < 0
    ):
        raise ValueError("Invalid Ground tracker obstruction duration")


class GroundStatus:
    def __init__(self, enabled: bool = False) -> None:
        self.enabled = enabled
        self.received: float | None = None
        self.value: dict[str, object] | None = None

    def receive(self, data: str, now: float) -> None:
        try:
            value = cast("dict[str, object]", json.loads(data))
            _validate_ground_value(value)
            json.dumps(value, allow_nan=False)
        except (ValueError, TypeError) as error:
            value: dict[str, object] = {
                "state": "error",
                "confidence_percent": 0.0,
                "correction_cm": None,
                "error": str(error),
            }
        self.value, self.received = value, now

    def status(self, now: float) -> dict[str, object]:
        if not self.enabled:
            return {
                "enabled": False,
                "state": "active",
                "confidence_percent": None,
                "correction_cm": None,
                "error": "",
                "detail": "Depth Ground tracker disabled",
            }
        age = now - self.received if self.received is not None else None
        if age is None or not 0 <= age <= MAX_STATUS_AGE_SECONDS:
            return {
                "enabled": True,
                "state": "starting" if age is None else "error",
                "confidence_percent": 0.0,
                "correction_cm": None,
                "source_age_seconds": age,
                "error": "Waiting for Ground tracker status"
                if age is None
                else "Ground tracker status is stale",
            }
        return {
            **cast("dict[str, object]", self.value),
            "enabled": True,
            "source_age_seconds": age,
        }
