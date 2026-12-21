"""ROS-free policy runtime; one inference and acknowledgement at a time."""

from __future__ import annotations

import argparse
import contextlib
import importlib
import json
import math
import os
import resource
import select
import sys
import time
from pathlib import Path
from typing import TYPE_CHECKING, TextIO, cast

from catbot_policy.protocol import MAX_LINE_BYTES, VERSION, validate_feedback

if TYPE_CHECKING:
    from collections.abc import Callable

    from catbot_policy.mapping import MappingData
    from catbot_policy.runtime import PolicyRuntime


class DiscardedError(Exception):
    """The host did not publish this result; leave action history unchanged."""


def _parse_args() -> tuple[argparse.ArgumentParser, argparse.Namespace]:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--bundle", type=Path)
    parser.add_argument("--preflight", action="store_true")
    parser.add_argument("--mapping", type=Path)
    parser.add_argument("--mapping-json", default="")
    parser.add_argument("--device", default="cpu")
    parser.add_argument(
        "--torch-compatibility", choices=["auto", "exact", "load"], default="auto"
    )
    parser.add_argument("--feedback-timeout", type=float, default=0.25)
    parser.add_argument("--ack-timeout", type=float, default=2.0)
    args = parser.parse_args()
    if args.mapping and args.mapping_json:
        parser.error("Use --mapping or --mapping-json, not both")
    if not math.isfinite(args.ack_timeout) or args.ack_timeout <= 0:
        parser.error("--ack-timeout must be finite and positive")
    return parser, args


class _ProtocolChannel:
    def __init__(self, output: TextIO) -> None:
        self.output = output

    def send(self, message: dict[str, object]) -> None:
        line = json.dumps({"version": VERSION, **message}, allow_nan=False) + "\n"
        if len(line.encode()) > MAX_LINE_BYTES:
            raise ValueError("Policy response exceeds protocol limit")
        self.output.write(line)
        self.output.flush()

    def read(self) -> dict[str, object]:
        line = sys.stdin.buffer.readline(MAX_LINE_BYTES + 1)
        if not line:
            raise EOFError("ROS host disconnected")
        if len(line) > MAX_LINE_BYTES or not line.endswith(b"\n"):
            raise ValueError("Invalid or oversized policy request")
        value = json.loads(line)
        if not isinstance(value, dict) or value.get("version") != VERSION:
            raise ValueError("Unsupported policy protocol")
        return cast("dict[str, object]", value)


def _preflight(args: argparse.Namespace, channel: _ProtocolChannel) -> None:
    torch = importlib.import_module("torch")

    device = torch.device(cast("str", args.device))
    if device.type not in ("cpu", "cuda"):
        raise ValueError("policy_device must be cpu or cuda[:index]")
    tensor = torch.zeros(1, device=device)
    if not torch.isfinite(tensor).all().item():
        raise ValueError("compute allocation was non-finite")
    channel.send({"type": "preflight", "available": True, "device": args.device})
    return


def _start_runtime(
    args: argparse.Namespace, channel: _ProtocolChannel, parser: argparse.ArgumentParser
) -> PolicyRuntime:
    policy_runtime = cast(
        "Callable[..., PolicyRuntime]",
        importlib.import_module("catbot_policy.runtime").PolicyRuntime,
    )

    if args.bundle is None:
        parser.error("--bundle is required unless --preflight is selected")
    runtime = policy_runtime(
        args.bundle.expanduser(),
        cast("MappingData", json.loads(cast("str", args.mapping_json)))
        if args.mapping_json
        else (cast("Path", args.mapping).expanduser() if args.mapping else None),
        cast("float", args.feedback_timeout),
        device=cast("str", args.device),
        torch_compatibility=(
            "load" if cast("str", args.device).startswith("cuda") else "exact"
        )
        if args.torch_compatibility == "auto"
        else cast("str", args.torch_compatibility),
    )
    channel.send(
        {
            "type": "ready",
            "hardware_startup_version": 3,
            "verified": True,
            "bundle_id": runtime.metadata["policy_sha256"],
            "dt": runtime.dt,
            "device": str(runtime.device),
            "metadata": runtime.metadata,
            "mapping": runtime.mapping.metadata,
            "python_version": sys.version.split()[0],
        }
    )
    return runtime


def _serve(
    runtime: PolicyRuntime, args: argparse.Namespace, channel: _ProtocolChannel
) -> None:
    while True:
        try:
            request = channel.read()
        except EOFError:
            return
        if request.get("type") != "step":
            raise ValueError("Expected a step request")
        identity = cast("int", request["id"])
        received = float(cast("float", request["feedback_received"]))
        now = time.monotonic()
        if (
            not math.isfinite(received)
            or not 0 <= now - received <= runtime.feedback_timeout
        ):
            channel.send({"type": "done", "id": identity, "published": False})
            continue
        runtime.update_feedback(validate_feedback(request["feedback"]), received)
        if request.get("startup_hold"):
            runtime.require_startup_hold()
        else:
            runtime.startup_hold = False
        runtime.set_command(cast("list[float]", request["command"]))
        started = time.monotonic()

        def propose(
            names: list[str], targets: list[float], identity: int = identity
        ) -> None:
            channel.send(
                {
                    "type": "action",
                    "id": identity,
                    "actuator_names": names,
                    "positions_degrees": targets,
                    "inference_seconds": runtime.last_inference_seconds,
                }
            )
            readable, _, _ = select.select(
                [sys.stdin.buffer], [], [], cast("float", args.ack_timeout)
            )
            if not readable:
                raise TimeoutError("ROS publication acknowledgement timed out")
            acknowledgement = channel.read()
            if (
                acknowledgement.get("type") != "ack"
                or acknowledgement.get("id") != identity
            ):
                raise ValueError("Invalid publication acknowledgement")
            if acknowledgement.get("published") is not True:
                raise DiscardedError

        try:
            published = runtime.step(time.monotonic(), propose)
        except DiscardedError:
            published = False
        except (ValueError, RuntimeError) as error:
            channel.send({"type": "error", "error": str(error)})
            return
        channel.send(
            {
                "type": "done",
                "id": identity,
                "published": published,
                "worker_seconds": time.monotonic() - started,
                "cpu_seconds": time.process_time(),
                "peak_rss_kib": resource.getrusage(resource.RUSAGE_SELF).ru_maxrss,
            }
        )


def main() -> None:
    parser, args = _parse_args()
    output = os.fdopen(os.dup(sys.stdout.fileno()), "w", buffering=1)
    os.dup2(sys.stderr.fileno(), sys.stdout.fileno())
    channel = _ProtocolChannel(output)

    with contextlib.redirect_stdout(sys.stderr):
        # Import PyTorch only after diagnostics are isolated from protocol stdout.
        if args.preflight:
            _preflight(args, channel)
            return
        runtime = _start_runtime(args, channel, parser)
        _serve(runtime, args, channel)


if __name__ == "__main__":
    main()
