"""Pair delayed camera poses with measurements captured at the same time."""

from __future__ import annotations

from typing import TYPE_CHECKING, Protocol, TypeVar, cast

if TYPE_CHECKING:
    from builtin_interfaces.msg import Time
    from std_msgs.msg import Header


class StampedMessage(Protocol):
    """Message carrying its own stamp."""

    stamp: Time


class HeaderStampedMessage(Protocol):
    """Message carrying a header stamp."""

    header: Header


_MessageT = TypeVar("_MessageT")


def stamp_seconds(message: StampedMessage | HeaderStampedMessage) -> float:
    stamp = (
        cast("HeaderStampedMessage", message).header.stamp
        if hasattr(message, "header")
        else cast("StampedMessage", message).stamp
    )
    return stamp.sec + stamp.nanosec * 1e-9


def align_samples(
    samples: dict[str, tuple[_MessageT, float]],
    history: dict[str, tuple[tuple[_MessageT, float], ...]],
    now: float,
    timeout: float,
) -> dict[str, tuple[_MessageT, float]]:
    """Keep odometry as the reference; existing snapshot gates validate the pair.

    Receipt freshness alone is insufficient: also bound capture age relative to
    the latest measurement so clock jumps cannot select an ancient sample.
    """
    if "odom" not in samples:
        return samples
    target = stamp_seconds(
        cast("StampedMessage | HeaderStampedMessage", samples["odom"][0])
    )
    result = dict(samples)
    for name in ("imu", "joints"):
        # A fresh report from a different clock epoch must remain visible to
        # snapshot validation, even if older history still matches odometry.
        if (
            name in samples
            and abs(
                stamp_seconds(
                    cast("StampedMessage | HeaderStampedMessage", samples[name][0])
                )
                - target
            )
            > timeout
        ):
            continue
        candidates = [
            sample
            for sample in history.get(name, ())
            if 0 <= now - sample[1] <= timeout
            and abs(
                stamp_seconds(cast("StampedMessage | HeaderStampedMessage", sample[0]))
                - target
            )
            <= timeout
        ]
        if candidates:
            result[name] = min(
                candidates,
                key=lambda sample: (
                    abs(
                        stamp_seconds(
                            cast("StampedMessage | HeaderStampedMessage", sample[0])
                        )
                        - target
                    ),
                    -sample[1],
                ),
            )
    return result
