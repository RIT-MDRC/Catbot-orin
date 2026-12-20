"""Prepare current-contract training checkpoints without a simulator or ROS."""

from __future__ import annotations

import argparse
import copy
import hashlib
import importlib
import importlib.metadata
import json
import os
import shlex
import sys
import tempfile
from dataclasses import dataclass
from pathlib import Path
from typing import TYPE_CHECKING, Protocol, cast

import torch

if TYPE_CHECKING:
    from collections.abc import Callable, Iterable

from catbot_policy.artifacts import (
    CHECKPOINT_PATTERN,
    DEFAULT_ENTITY,
    DEFAULT_PROJECT,
    NAME_PATTERN,
    RUN_FILES,
    available_models,
    checkpoint_name,
    policy_directory,
)
from catbot_policy.artifacts import (
    run_path as normalize_run_path,
)
from catbot_policy.configuration import SETTINGS
from catbot_policy.files import sha256_file
from catbot_policy.rollout_setup import find_rollout_repository, prepare_rollout
from catbot_policy.runtime import PolicyRuntime, validate_action, validate_metadata


class _Download(Protocol):
    def close(self) -> None: ...


class WandbFile(Protocol):
    """One file in a W&B run, as used by checkpoint selection."""

    name: str

    def download(self, *, root: str, replace: bool) -> _Download: ...


class WandbRun(Protocol):
    """One W&B run, as used by checkpoint selection."""

    id: str

    def files(self) -> Iterable[WandbFile]: ...


class WandbApi(Protocol):
    """W&B API surface used to select and download checkpoints."""

    default_entity: str | None

    def run(self, path: str) -> WandbRun: ...

    def runs(self, path: str, *, order: str) -> Iterable[WandbRun]: ...


class _TensorDict(Protocol):
    """TensorDict construction result passed to the RSL-RL actor."""


class _JitActor(Protocol):
    def cpu(self) -> _JitActor: ...

    def eval(self) -> _JitActor: ...


class _Actor(Protocol):
    """RSL-RL actor surface used by checkpoint export."""

    def load_state_dict(self, state: object, *, strict: bool) -> object: ...

    def eval(self) -> _Actor: ...

    def as_jit(self) -> _JitActor: ...

    def __call__(self, observations: _TensorDict) -> torch.Tensor: ...


class _WandbModule(Protocol):
    """W&B module surface used by the deployment CLI."""

    Error: type[Exception]

    def login(self) -> None: ...

    Api: Callable[[], WandbApi]


def latest_checkpoint(files: Iterable[str]) -> str | None:
    checkpoints = (
        (int(match[1]), name)
        for name in files
        if (match := CHECKPOINT_PATTERN.fullmatch(name))
    )
    return max(checkpoints, default=(None, None))[1]


def select_run(
    api: WandbApi,
    run_path: str | None,
    entity: str | None,
    project: str,
    checkpoint: str | None,
) -> tuple[str, dict[str, WandbFile], str]:
    if run_path:
        run = api.run(run_path)
        files = {file.name: file for file in run.files()}
        name = checkpoint or latest_checkpoint(files)
        if name is None:
            raise ValueError(f"Run {run_path} has no model_N.pt checkpoints")
        missing = {*RUN_FILES, name} - files.keys()
        if missing:
            raise ValueError(f"Run {run_path} is missing: {', '.join(sorted(missing))}")
        return run_path, files, name

    entity = entity or api.default_entity
    if not isinstance(entity, str) or not NAME_PATTERN.fullmatch(entity):
        raise ValueError("Set WANDB_ENTITY or pass --entity")
    for run in api.runs(f"{entity}/{project}", order="-created_at"):
        files = {file.name: file for file in run.files()}
        name = latest_checkpoint(files)
        if name is not None and set(RUN_FILES) <= files.keys():
            path = f"{entity}/{project}/{run.id}"
            if not NAME_PATTERN.fullmatch(run.id):
                raise ValueError("W&B returned an invalid run ID")
            return path, files, name
    raise ValueError(f"No complete training runs found in {entity}/{project}")


def checkpoint_metadata(
    checkpoint: Path,
) -> tuple[dict[str, object], dict[str, object]]:
    """Check the saved manifest before deserializing any checkpoint weights."""
    root = checkpoint.parent
    config = cast("dict[str, object]", json.loads((root / "config.json").read_text()))
    manifest = cast(
        "dict[str, object]", json.loads((root / "manifest.json").read_text())
    )
    if manifest["schema_version"] != 1:
        raise ValueError("Unsupported training manifest version")
    if "robot" not in config:
        raise ValueError("Checkpoint predates the 12-actuator policy; retrain it")
    if sha256_file(root / "model.xml") != manifest["model_sha256"]:
        raise ValueError("Saved model checksum does not match the training manifest")
    if any(config[key] != manifest[key] for key in ("environment", "robot", "runner")):
        raise ValueError("Saved configuration does not match the training manifest")
    versions = cast("dict[str, object]", manifest["dependency_versions"])
    if versions["rsl-rl-lib"] != importlib.metadata.version("rsl-rl-lib"):
        raise ValueError(
            "Checkpoint RSL-RL version differs from the deployment exporter"
        )
    saved_torch = versions["torch"]
    if (
        not isinstance(saved_torch, str)
        or saved_torch.split("+")[0] != torch.__version__.split("+")[0]
    ):
        raise ValueError("Checkpoint and deployment PyTorch versions must match")
    metadata = {
        "schema_version": 1,
        "torch_version": torch.__version__.split("+")[0],
        "policy_sha256": "0" * 64,
        "model_sha256": manifest["model_sha256"],
        "policy_contract": manifest["policy_contract"],
        "settings": {
            name: cast("dict[str, object]", config["environment"])[name]
            for name in SETTINGS
            if name in cast("dict[str, object]", config["environment"])
        },
    }
    validate_metadata(metadata)
    return config, metadata


def export_checkpoint(checkpoint: Path, output: Path) -> Path:
    """Use RSL-RL's own actor/export wrapper, retaining learned normalization."""
    if output.exists():
        raise ValueError(f"Output already exists: {output}")
    config, metadata = checkpoint_metadata(checkpoint)
    runner = cast("dict[str, object]", config["runner"])
    actor_config = copy.deepcopy(cast("dict[str, object]", runner["actor"]))
    if actor_config.pop("class_name") != "MLPModel":
        raise ValueError("Only the current MLPModel actor is supported")
    if cast("dict[str, object]", runner["obs_groups"])["actor"] != ["actor"]:
        raise ValueError("Unsupported actor observation groups")
    distribution = cast(
        "dict[str, object] | None", actor_config.get("distribution_cfg")
    )
    if (
        distribution is not None
        and distribution["class_name"] != "GaussianDistribution"
    ):
        raise ValueError("Unsupported actor output distribution")

    mlp_model = cast(
        "Callable[..., _Actor]", importlib.import_module("rsl_rl.models").MLPModel
    )
    tensor_dict = cast(
        "Callable[..., _TensorDict]",
        importlib.import_module("tensordict").TensorDict,
    )

    torch.set_num_threads(1)
    dimension = int(
        cast(
            "int",
            cast("dict[str, object]", metadata["policy_contract"])[
                "observation_dimension"
            ],
        )
    )
    observations = tensor_dict({"actor": torch.zeros(1, dimension)}, batch_size=[1])
    actor = mlp_model(observations, {"actor": ["actor"]}, "actor", 12, **actor_config)
    weights = cast(
        "dict[str, object]",
        torch.load(checkpoint, map_location="cpu", weights_only=True),
    )
    actor.load_state_dict(weights["actor_state_dict"], strict=True)
    actor.eval()
    exported = torch.jit.script(actor.as_jit().cpu().eval())
    output.mkdir(parents=True)
    exported.save(str(output / "policy.pt"))
    metadata["policy_sha256"] = sha256_file(output / "policy.pt")
    (output / "policy.json").write_text(json.dumps(metadata, indent=2) + "\n")

    # Load through the same path as the ROS node and check deterministic parity.
    runtime = PolicyRuntime(output)
    generator = torch.Generator().manual_seed(0)
    with torch.inference_mode():
        for inputs in (
            torch.zeros(1, dimension),
            torch.randn(1, dimension, generator=generator) * 2 + 3,
        ):
            expected = actor(tensor_dict({"actor": inputs}, batch_size=[1]))
            actual = runtime.actor(inputs)
            validate_action(actual)
            torch.testing.assert_close(actual, expected)
    return output


@dataclass(frozen=True)
class PreparePolicyRequest:
    run_path: str | None = None
    entity: str | None = None
    project: str = "catbot"
    checkpoint: str | None = None
    directory: Path | None = None
    rollout_repository: Path | None = None


def prepare_policy(api: WandbApi, request: PreparePolicyRequest | None = None) -> Path:
    request = request or PreparePolicyRequest()
    run_path, files, checkpoint = select_run(
        api,
        request.run_path,
        request.entity,
        request.project,
        request.checkpoint,
    )
    directory = (request.directory or policy_directory()).expanduser().resolve()
    directory.mkdir(parents=True, exist_ok=True)
    sys.stdout.write(f"Selected {run_path} / {checkpoint}\n")
    sys.stdout.flush()
    with tempfile.TemporaryDirectory(dir=directory, prefix=".download-") as temporary:
        staging = Path(temporary)
        names = (*RUN_FILES, checkpoint)
        for name in names:
            sys.stdout.write(f"Downloading {name}\n")
            sys.stdout.flush()
            files[name].download(root=str(staging), replace=True).close()
        hashes = {name: sha256_file(staging / name) for name in names}
        fingerprint = hashlib.sha256(
            json.dumps(hashes, sort_keys=True).encode()
        ).hexdigest()
        destination = directory.joinpath(
            *run_path.split("/"), f"{Path(checkpoint).stem}-{fingerprint}"
        )
        bundle = destination / "bundle"
        if destination.exists():
            PolicyRuntime(bundle)
        else:
            export_checkpoint(staging / checkpoint, staging / "bundle")
            (staging / "bundle/source.json").write_text(
                json.dumps(
                    {"run": run_path, "checkpoint": checkpoint, "sha256": hashes},
                    indent=2,
                )
                + "\n"
            )
            destination.parent.mkdir(parents=True, exist_ok=True)
            staging.rename(destination)

    if request.rollout_repository is not None:
        prepare_rollout(Path(request.rollout_repository), bundle.parent)

    # A single selected-run link supplies both model files and the policy bundle.
    # This is a fixed local selection, not a W&B query at launch time.
    with tempfile.TemporaryDirectory(dir=directory, prefix=".select-run-") as temporary:
        selected = Path(temporary) / "selected"
        selected.symlink_to(destination, target_is_directory=True)
        selected.replace(directory / "selected")

    # Retain the existing bundle-only alias for older callers.
    with tempfile.TemporaryDirectory(dir=directory, prefix=".select-") as temporary:
        link = Path(temporary) / "latest"
        link.symlink_to("selected/bundle", target_is_directory=True)
        link.replace(directory / "latest")
    return bundle


def _resolve_args(parser: argparse.ArgumentParser, args: argparse.Namespace) -> None:
    if args.run_id:
        if args.run:
            parser.error("Use either positional run or --run-id")
        args.run = args.run_id
    if args.checkpoint_number is not None:
        if args.checkpoint:
            parser.error("Use either positional checkpoint or --checkpoint")
        args.checkpoint = args.checkpoint_number
    if not args.run and not args.latest:
        parser.error("Specify RUN_ID for a fixed run, or explicitly use --latest")
    if args.run and args.latest:
        parser.error("Choose an explicit run or --latest, not both")
    try:
        if args.run:
            args.run = normalize_run_path(
                cast("str", args.run),
                cast("str", args.entity),
                cast("str", args.project),
            )
        if args.checkpoint:
            args.checkpoint = checkpoint_name(args.checkpoint)
    except ValueError as error:
        parser.error(f"{error}\n{available_models(cast('Path', args.directory))}")
    if not NAME_PATTERN.fullmatch(cast("str", args.project)):
        parser.error("project must be a W&B project name")
    if args.checkpoint and (
        not args.run or not CHECKPOINT_PATTERN.fullmatch(cast("str", args.checkpoint))
    ):
        parser.error("checkpoint must be model_N.pt and requires an explicit run")


def main(argv: list[str] | None = None) -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", nargs="?", help="RUN_ID or ENTITY/PROJECT/RUN_ID")
    parser.add_argument(
        "checkpoint",
        nargs="?",
        help="Checkpoint number or model_N.pt; omitted selects latest in this run",
    )
    parser.add_argument("--run-id", help="Alternative to positional RUN_ID")
    parser.add_argument(
        "--checkpoint",
        dest="checkpoint_number",
        help="Alternative checkpoint number or model_N.pt",
    )
    parser.add_argument(
        "--latest",
        action="store_true",
        help="Explicitly select the newest complete W&B run",
    )
    parser.add_argument(
        "--entity", default=os.environ.get("WANDB_ENTITY", DEFAULT_ENTITY)
    )
    parser.add_argument(
        "--project", default=os.environ.get("WANDB_PROJECT", DEFAULT_PROJECT)
    )
    parser.add_argument(
        "--directory",
        type=Path,
        default=policy_directory(),
        help="Policy cache directory",
    )
    parser.add_argument(
        "--login", action="store_true", help="Log in to W&B before downloading"
    )
    parser.add_argument(
        "--rollout-repository",
        type=Path,
        help="Simulator project (default: discover external/catbot_sim_rollout)",
    )
    parser.add_argument(
        "--skip-rollout-setup",
        action="store_true",
        help="Prepare only the policy bundle, without updating the simulator",
    )
    args = parser.parse_args(argv)
    _resolve_args(parser, args)

    wandb = cast("_WandbModule", importlib.import_module("wandb"))

    try:
        if args.login:
            wandb.login()
        bundle = prepare_policy(
            wandb.Api(),
            PreparePolicyRequest(
                run_path=cast("str | None", args.run),
                entity=cast("str | None", args.entity),
                project=cast("str", args.project),
                checkpoint=cast("str | None", args.checkpoint),
                directory=cast("Path", args.directory),
                rollout_repository=(
                    None
                    if args.skip_rollout_setup
                    else cast("Path | None", args.rollout_repository)
                    or find_rollout_repository()
                ),
            ),
        )
    except (
        OSError,
        ValueError,
        KeyError,
        TypeError,
        RuntimeError,
        AssertionError,
        wandb.Error,
    ) as error:
        parser.exit(
            1,
            "Policy preparation failed: "
            f"{error}\n{available_models(cast('Path', args.directory))}\n",
        )
    sys.stdout.write(f"run_directory: {bundle.parent}\n")
    sys.stdout.write(f"policy_bundle: {bundle}\n")
    sys.stdout.write(
        "Selected local run: "
        f"{cast('Path', args.directory).expanduser().resolve() / 'selected'}\n"
    )
    sys.stdout.write(f"Ready: {bundle}\n")
    sys.stdout.write("Run in a built, sourced ROS workspace:\n")
    sys.stdout.write(
        "  "
        + shlex.join(
            [
                "ros2",
                "launch",
                "catbot_supervisor_orin",
                "orin.launch.py",
                f"policy_bundle:={bundle}",
            ]
        )
        + "\n"
    )


if __name__ == "__main__":
    main()
