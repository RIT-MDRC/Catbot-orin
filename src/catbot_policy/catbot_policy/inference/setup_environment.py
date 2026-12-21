"""Prepare independent CPU or Jetson CUDA policy environments on the target host."""

import argparse
import importlib
import os
import sys
from pathlib import Path

# Bare-script invocation (python3, no ROS/PYTHONPATH): mirror run_worker.py so
# catbot_policy and its catbot_description sibling resolve from the source tree.
POLICY_ROOT_DIR = Path(__file__).resolve().parents[2]
INFERENCE_DIR = Path(__file__).resolve().parent
sys.path.insert(0, str(POLICY_ROOT_DIR))
description_root = os.environ.get(
    "CATBOT_DESCRIPTION_PACKAGE_ROOT",
    str(POLICY_ROOT_DIR.parent / "catbot_description"),
)
sys.path.insert(0, description_root)
sys.path.insert(0, str(POLICY_ROOT_DIR.parent / "catbot_supervisor_orin"))
inference_python = importlib.import_module(
    "catbot_policy.configuration"
).inference_python
run_process = importlib.import_module("catbot_supervisor_orin.process").run_process


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--device", choices=["cpu", "cuda"], default="cpu")
    parser.add_argument("--python", default="auto")
    parser.add_argument("--environment", type=Path)
    parser.add_argument("--uv", default="uv")
    source = parser.add_mutually_exclusive_group()
    source.add_argument(
        "--torch-wheel", help="Path or URL to a trusted JetPack-compatible Torch wheel"
    )
    source.add_argument(
        "--system-site-packages",
        action="store_true",
        help="Reuse CUDA Torch already installed for the selected base Python",
    )
    args = parser.parse_args()
    cuda = args.device == "cuda"
    if cuda and not (args.torch_wheel or args.system_site_packages):
        parser.error("CUDA requires --torch-wheel or --system-site-packages")
    if not cuda and (args.torch_wheel or args.system_site_packages):
        parser.error(
            "CPU uses the locked project; CUDA package sources are not applicable"
        )
    environment = (
        (args.environment or INFERENCE_DIR / (".venv-cuda" if cuda else ".venv"))
        .expanduser()
        .resolve()
    )
    selected_python = (
        "/usr/bin/python3"
        if args.system_site_packages and args.python == "auto"
        else inference_python(args.device, args.python)
    )
    env = os.environ.copy()
    for key in ("PYTHONPATH", "PYTHONHOME", "VIRTUAL_ENV", "UV_PROJECT_ENVIRONMENT"):
        env.pop(key, None)
    env["UV_PROJECT_ENVIRONMENT"] = str(environment)

    def run(*command: object) -> None:
        run_process(command, env=env, check=True)

    interpreter = environment / "bin/python"
    if cuda:
        if not environment.exists():
            run(
                args.uv,
                "venv",
                "--python",
                selected_python,
                *(["--system-site-packages"] if args.system_site_packages else []),
                str(environment),
            )
        elif not interpreter.is_file():
            parser.error(f"Existing environment has no Python: {environment}")
        if args.system_site_packages:
            config = (environment / "pyvenv.cfg").read_text().lower()
            if "include-system-site-packages = true" not in config:
                parser.error("Use a new environment path for --system-site-packages")
        if args.torch_wheel:
            # Never resolve torch from PyPI or apply the CPU project's lock here.
            run(
                args.uv,
                "pip",
                "install",
                "--python",
                str(interpreter),
                "numpy>=1.26,<2",
                args.torch_wheel,
            )
    else:
        run(
            args.uv,
            "sync",
            "--locked",
            "--project",
            str(INFERENCE_DIR),
            "--python",
            selected_python,
        )
    # Target-only diagnostic: no ROS, policy, camera, motors or simulation is started.
    diagnostic = (
        "import sys, torch; "
        "print('Python:', sys.version.split()[0]); "
        "print('PyTorch:', torch.__version__); "
        "print('CUDA build:', torch.version.cuda); "
    )
    if cuda:
        diagnostic += (
            "assert torch.cuda.is_available(), 'No usable CUDA in this environment'; "
            "print('GPU:', torch.cuda.get_device_name(0)); "
            "torch.zeros(1, device='cuda'); torch.cuda.synchronize(); "
        )
    # uv also checks that a pre-existing environment matches --python.
    run(
        args.uv,
        "run",
        "--no-sync",
        "--project",
        str(INFERENCE_DIR / "cuda" if cuda else INFERENCE_DIR),
        "--python",
        selected_python,
        "python",
        "-c",
        diagnostic,
    )
    sys.stdout.write(f"Prepared {args.device} policy environment: {environment}\n")
    sys.stdout.flush()


if __name__ == "__main__":
    main()
