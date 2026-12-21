"""Run bounded Cosmic Ray campaigns against disposable source snapshots."""

import argparse
import ast
import hashlib
import json
import logging
import os
import re
import shlex
import shutil
import sys
import tempfile
from collections import Counter
from importlib.metadata import version
from pathlib import Path

from cosmic_ray.work_db import use_db
from cosmic_ray.work_item import WorkerOutcome, WorkResult

PROJECT_ROOT_DIR = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(PROJECT_ROOT_DIR / "src/catbot_supervisor_orin"))
from catbot_supervisor_orin.process import run_process

logger = logging.getLogger(__name__)

SIM = "src/catbot_sim/catbot_sim/"
SUPERVISOR = "src/catbot_supervisor_orin/"

# Conventional, behavior-changing operators. Exclude nonsensical arithmetic
# substitutions (e.g. float bit shifts), rather than inflating kills with them.
OPERATORS = re.compile(
    r"core/(ReplaceComparisonOperator_(Eq_NotEq|NotEq_Eq|Lt_LtE|LtE_Lt|"
    r"Gt_GtE|GtE_Gt|Lt_GtE|Gt_LtE|LtE_Gt|GtE_Lt|Is_IsNot|IsNot_Is)|"
    r"ReplaceBinaryOperator_(Add_Sub|Sub_Add|Mul_Div|Div_Mul)|"
    r"ReplaceTrueWithFalse|ReplaceFalseWithTrue|ReplaceAndWithOr|"
    r"ReplaceOrWithAnd|ReplaceUnaryOperator_Delete_Not|AddNot|"
    r"NumberReplacer|ZeroIterationForLoop|ReplaceContinueWithBreak|"
    r"ReplaceBreakWithContinue)\Z"
)


def profiles():
    geometry_tests = (
        "tests/test_ground_geometry.py"
        if (PROJECT_ROOT_DIR / "tests/test_ground_geometry.py").exists()
        else "tests/test_ground.py"
    )
    return {
        "tracker": {
            "modules": {SIM + "ground.py": ("GroundFilter.", "GroundTracker.")},
            "tests": ["tests/test_ground.py"],
        },
        "geometry": {
            "modules": {
                SIM + "ground.py": ("ground_reference",),
                SIM + "ground_fit.py": ("floor_plane",),
                SIM + "ground_worker.py": ("GroundEstimator.", "_serve"),
            },
            "tests": [geometry_tests, "tests/test_ground_worker.py"],
        },
        "commands": {
            "modules": {
                SIM + "bridge.py": tuple(
                    "Bridge." + name
                    for name in (
                        "velocity",
                        "set_ground_override",
                        "publish_operator_cmd_locked",
                        "publish_operator_cmd",
                        "run_worker",
                    )
                )
            },
            "tests": ["tests/test_bridge.py"],
        },
        "status": {
            "modules": {
                SUPERVISOR + "catbot_supervisor_orin/ground_status.py": (
                    "GroundStatus.",
                )
            },
            "tests": [SUPERVISOR + "test/test_ground_status.py"],
        },
    }


def body_ranges(path):
    ranges = []

    def visit(statements, prefix=""):
        for statement in statements:
            if isinstance(statement, ast.ClassDef):
                visit(statement.body, prefix + statement.name + ".")
            elif isinstance(statement, (ast.FunctionDef, ast.AsyncFunctionDef)):
                ranges.append(
                    (
                        statement.body[0].lineno,
                        statement.end_lineno,
                        prefix + statement.name,
                    )
                )

    visit(ast.parse(path.read_text()).body)
    return ranges


def snapshot(destination):
    ignore = shutil.ignore_patterns(
        ".git",
        ".venv*",
        "__pycache__",
        "*.egg-info",
        "build",
        "install",
        "log",
        "node_modules",
        "artifacts",
        "mutation",
    )
    for directory in (
        "tests",
        "src/catbot_sim",
        "src/catbot_policy",
        "src/catbot_supervisor_orin",
        "external/catbot-common/src",
        "external/Catbot/src",
        "external/Catbot/tests/fixtures",
    ):
        shutil.copytree(
            PROJECT_ROOT_DIR / directory,
            destination / directory,
            symlinks=True,
            ignore=ignore,
        )
    for name in ("pytest.ini", "conftest.py"):
        shutil.copy2(PROJECT_ROOT_DIR / name, destination / name)


def hashes(work, paths):
    return {
        path: hashlib.sha256((work / path.split("::", 1)[0]).read_bytes()).hexdigest()
        for path in paths
    }


def run_profile(name, profile, output, baseline_only=False):
    folder = output / name
    work = folder / "work"
    folder.mkdir()
    snapshot(work)
    env = dict(
        os.environ,
        PYTEST_DISABLE_PLUGIN_AUTOLOAD="1",
        PYTHONDONTWRITEBYTECODE="1",
        OMP_NUM_THREADS="1",
    )
    # Child adapters must import the snapshot too, not an installed original.
    env["PYTHONPATH"] = os.pathsep.join(
        [
            str(work / "src/catbot_sim"),
            str(work / "src/catbot_supervisor_orin"),
            str(work / "external/catbot-common/src/catbot_supervisor"),
            str(work / "external/catbot-common/src/catbot_description"),
            str(work / "src/catbot_policy"),
            env.get("PYTHONPATH", ""),
        ]
    )
    timeout = 15
    command = shlex.join(
        [
            sys.executable,
            "-m",
            "pytest",
            "-c",
            "pytest.ini",
            "-xq",
            "--tb=short",
            "-m",
            "not ros",
            *profile["tests"],
        ]
    )
    manifest = {
        "test_command": command,
        "cosmic_ray_version": version("cosmic-ray"),
        "python_version": sys.version,
        "source_sha256": hashes(work, profile["modules"]),
        "test_sha256": hashes(work, profile["tests"]),
        "context_sha256": hashes(
            work,
            [
                "pytest.ini",
                "conftest.py",
                "external/Catbot/tests/fixtures/contract.json",
            ],
        ),
    }
    (folder / "manifest.json").write_text(json.dumps(manifest, indent=2) + "\n")
    config = folder / "cosmic-ray.toml"
    config.write_text(
        "[cosmic-ray]\nmodule-path = "
        + json.dumps(list(profile["modules"]))
        + f"\ntimeout = {timeout}\nexcluded-modules = []\ntest-command = "
        + json.dumps(command)
        + '\n[cosmic-ray.distributor]\nname = "local"\n'
    )
    cosmic = str(Path(sys.executable).with_name("cosmic-ray"))

    def invoke(arguments):
        result = run_process(
            [cosmic, *arguments],
            cwd=work,
            env=env,
            text=True,
            capture_output=True,
            check=False,
        )
        (folder / (arguments[0] + ".log")).write_text(result.stdout + result.stderr)
        if result.returncode:
            raise RuntimeError(f"{name}: {arguments[0]} failed; see {folder}")

    invoke(["baseline", str(config)])
    if baseline_only:
        return {"profile": name, "baseline": "passed"}
    database = folder / "session.sqlite"
    invoke(["init", str(config), str(database)])
    ranges = {path: body_ranges(work / path) for path in profile["modules"]}
    with use_db(database) as db:
        total = db.num_work_items
        selected = 0
        for item in db.work_items:
            mutation = item.mutations[0]
            path = str(mutation.module_path)
            allowed = profile["modules"][path]
            function = next(
                (
                    function
                    for start, end, function in ranges[path]
                    if start <= mutation.start_pos[0] <= end
                ),
                "",
            )
            if OPERATORS.fullmatch(mutation.operator_name) and any(
                function == target
                or (target.endswith(".") and function.startswith(target))
                for target in allowed
            ):
                selected += 1
            else:
                db.set_result(
                    item.job_id,
                    WorkResult(
                        WorkerOutcome.SKIPPED,
                        output="Outside documented operator/function-body scope",
                    ),
                )
    logger.info(
        "%s: baseline passed; %s selected / %s generated mutants", name, selected, total
    )
    invoke(["exec", str(config), str(database)])
    if hashes(work, profile["modules"]) != manifest["source_sha256"]:
        raise RuntimeError(f"{name}: Cosmic Ray did not restore the source snapshot")
    return summarize(folder, name)


def summarize(folder, name):
    database = folder / "session.sqlite"
    counts, results = Counter(), []
    with use_db(database) as db:
        if db.num_results != db.num_work_items:
            raise RuntimeError("Campaign is still running: " + str(folder))
        total = db.num_work_items
        selected = sum(
            result.worker_outcome != WorkerOutcome.SKIPPED
            for _, result in db.completed_work_items
        )
    with use_db(database) as db:
        for item, result in db.completed_work_items:
            if result.worker_outcome == WorkerOutcome.SKIPPED:
                continue
            category = result.test_outcome.value if result.test_outcome else "invalid"
            if result.output == "timeout":
                category = "timed_out"
            elif category == "incompetent" or any(
                marker in (result.output or "")
                for marker in ("ERROR collecting", "SyntaxError")
            ):
                category = "invalid"
            counts[category] += 1
            mutation = item.mutations[0]
            results.append(
                {
                    "id": item.job_id,
                    "module": str(mutation.module_path),
                    "line": mutation.start_pos[0],
                    "operator": mutation.operator_name,
                    "occurrence": mutation.occurrence,
                    "outcome": category,
                    "diff": result.diff,
                    "output": result.output,
                }
            )
    evaluated = counts["killed"] + counts["survived"]
    manifest = json.loads((folder / "manifest.json").read_text())
    summary = {
        **manifest,
        "profile": name,
        "baseline": "passed",
        "generated": total,
        "selected": selected,
        "counts": dict(counts),
        "mutation_score_percent": round(100 * counts["killed"] / evaluated, 2)
        if evaluated
        else None,
        "operator_catalogue": OPERATORS.pattern,
    }
    (folder / "results.json").write_text(
        json.dumps({**summary, "mutants": results}, indent=2) + "\n"
    )
    logger.info("%s", json.dumps(summary))
    return summary


def main():
    logging.basicConfig(level=logging.INFO, format="%(message)s")
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--profile", choices=["all", *profiles()], default="all")
    parser.add_argument("--output", type=Path)
    parser.add_argument("--baseline-only", action="store_true")
    parser.add_argument(
        "--summarize",
        type=Path,
        help="Refresh reports for an existing completed campaign",
    )
    args = parser.parse_args()
    if args.summarize:
        source = args.summarize.resolve()
        folders = (
            [source] if (source / "session.sqlite").exists() else list(source.iterdir())
        )
        summaries = [
            summarize(folder, folder.name)
            for folder in folders
            if folder.name in profiles() and (folder / "session.sqlite").exists()
        ]
        if not summaries:
            parser.error("No completed campaign found")
        return
    output = (
        args.output.resolve()
        if args.output
        else Path(tempfile.mkdtemp(prefix="catbot-mutations-"))
    )
    if output.is_relative_to(PROJECT_ROOT_DIR) or PROJECT_ROOT_DIR.is_relative_to(
        output
    ):
        parser.error("Mutation output must be outside the source checkout")
    output.mkdir(exist_ok=True, parents=True)
    if any(output.iterdir()):
        parser.error("Choose a new, empty output directory")
    chosen = (
        ["tracker", "geometry", "commands", "status"]
        if args.profile == "all"
        else [args.profile]
    )
    logger.info("Mutation artifacts: %s", output)
    summaries = [
        run_profile(name, profiles()[name], output, args.baseline_only)
        for name in chosen
    ]
    (output / "summary.json").write_text(json.dumps(summaries, indent=2) + "\n")


if __name__ == "__main__":
    main()
