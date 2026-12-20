"""Fail if any inline lint/type suppression comment appears in the tree.

Total ban: no per-line and no file-level suppressions, in either the
classic comment syntax or Ruff's newer comment syntax. The only escape
hatches are per-file-ignores entries in ruff.toml and ty baseline
entries, both visible in review. Pattern fragments are joined at
runtime so this script does not match itself.
"""

from __future__ import annotations

import re
import sys
from pathlib import Path

PATTERN = re.compile(
    "|".join(
        [
            "no" + "qa",
            "type:" + r"\s*ignore",
            "ty:" + r"\s*ignore",
            "pyright:" + r"\s*ignore",
            "pylint:" + r"\s*disable",
            "fmt:" + r"\s*(off|skip)",
            "ruff:" + r"\s*(ignore|file-ignore|no" + "qa)",
        ]
    )
)
EXCLUDED_PARTS = {
    ".venv",
    "__pycache__",
    "external",
    "samples",
    "zed-ros2-wrapper",
    "catbot_description",
    "catbot_interfaces",
    "catbot_supervisor",
}
DEFAULT_ROOTS = ("src", "tests", "scripts")


def find_suppressions(roots: list[Path]) -> list[str]:
    """Return ``path:line: text`` for every banned suppression found."""
    hits = []
    for root in roots:
        paths = [root] if root.is_file() else sorted(root.rglob("*.py"))
        for path in paths:
            if EXCLUDED_PARTS.intersection(path.parts):
                continue
            for number, line in enumerate(
                path.read_text(encoding="utf-8").splitlines(), start=1
            ):
                if PATTERN.search(line):
                    hits.append(f"{path}:{number}: {line.strip()}")
    return hits


def main(argv: list[str]) -> int:
    """Scan the given roots, or src/tests/scripts by default."""
    repo = Path(__file__).resolve().parent.parent
    roots = [Path(arg) for arg in argv] or [repo / name for name in DEFAULT_ROOTS]
    hits = find_suppressions(roots)
    for hit in hits:
        sys.stdout.write(f"{hit}\n")
    if hits:
        sys.stdout.write(
            f"{len(hits)} inline suppression(s) banned; use ruff.toml instead\n"
        )
        return 1
    sys.stdout.write("no inline suppressions found\n")
    return 0


if __name__ == "__main__":
    raise SystemExit(main(sys.argv[1:]))
