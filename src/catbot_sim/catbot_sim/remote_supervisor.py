import json
import os
import select
import shutil
import signal
import subprocess
import sys
import time

BOOTSTRAP = (
    "catbot_environment=$1; catbot_overlay=$2; shift 2; "
    'catbot_argv=("$@"); set --; '
    'source "$catbot_environment" && source "$catbot_overlay" && '
    'exec "${catbot_argv[@]}"'
)


def launch_command(config):
    if not isinstance(config, dict) or set(config) != {
        "environment",
        "overlay",
        "argv",
    }:
        raise ValueError("remote launch requires environment, overlay and argv")
    paths = [config["environment"], config["overlay"]]
    argv = config["argv"]
    if (
        not all(isinstance(path, str) and path and "\0" not in path for path in paths)
        or not isinstance(argv, list)
        or not argv
        or not all(isinstance(part, str) and "\0" not in part for part in argv)
        or not argv[0]
    ):
        raise ValueError("invalid remote launch arguments")
    bash = shutil.which("bash")
    if bash is None:
        raise FileNotFoundError("bash executable not found")
    return [bash, "-c", BOOTSTRAP, "catbot-remote", *paths, *argv]


def main():
    config = json.loads(sys.argv[1])
    stopping = False

    def stop(*_):
        nonlocal stopping
        stopping = True

    for sig in (signal.SIGHUP, signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, stop)
    child = subprocess.Popen(
        launch_command(config),
        start_new_session=True,
        stdin=subprocess.DEVNULL,
    )
    try:
        deadline = time.monotonic() + 10
        while child.poll() is None and not stopping:
            ready, _, _ = select.select([sys.stdin], [], [], 1)
            if ready:
                if not os.read(sys.stdin.fileno(), 4096):
                    break
                deadline = time.monotonic() + 10
            if time.monotonic() > deadline:
                break
    finally:
        try:
            os.killpg(child.pid, signal.SIGINT)
            child.wait(timeout=5)
        except subprocess.TimeoutExpired:
            os.killpg(child.pid, signal.SIGTERM)
            try:
                child.wait(timeout=3)
            except subprocess.TimeoutExpired:
                os.killpg(child.pid, signal.SIGKILL)
                child.wait()
        except ProcessLookupError:
            pass
        finally:
            # A reaped launch leader does not prove that every descendant exited.
            try:
                os.killpg(child.pid, signal.SIGKILL)
            except ProcessLookupError:
                pass
    sys.exit(child.returncode or 0)


if __name__ == "__main__":
    main()
