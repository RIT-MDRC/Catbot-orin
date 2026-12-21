"""Lint guards: the suppression ban must catch violations."""

import sys
from pathlib import Path

from catbot_supervisor_orin.process import run_process

PROJECT_ROOT_DIR = Path(__file__).resolve().parents[1]
SCRIPT = PROJECT_ROOT_DIR / "scripts/check_no_inline_suppressions.py"


def run_guard(root):
    return run_process(
        [sys.executable, str(SCRIPT), str(root)],
        capture_output=True,
        text=True,
        check=False,
    )


def test_suppression_guard_accepts_clean_tree(tmp_path):
    (tmp_path / "clean.py").write_text("value = 1\n", encoding="utf-8")
    result = run_guard(tmp_path)
    assert result.returncode == 0
    assert "no inline suppressions" in result.stdout


def test_suppression_guard_rejects_planted_suppression(tmp_path):
    planted = "value = 1  # " + "no" + "qa\n"
    (tmp_path / "planted.py").write_text(planted, encoding="utf-8")
    result = run_guard(tmp_path)
    assert result.returncode == 1
    assert "planted.py:1" in result.stdout


def test_suppression_guard_rejects_ruff_ignore(tmp_path):
    planted = "value = 1  # " + "ruff: " + "ignore[F401]\n"
    (tmp_path / "planted.py").write_text(planted, encoding="utf-8")
    result = run_guard(tmp_path)
    assert result.returncode == 1
    assert "planted.py:1" in result.stdout


def test_suppression_guard_rejects_ruff_file_ignore(tmp_path):
    planted = "# " + "ruff: " + "file-ignore[F401]\nvalue = 1\n"
    (tmp_path / "planted.py").write_text(planted, encoding="utf-8")
    result = run_guard(tmp_path)
    assert result.returncode == 1
    assert "planted.py:1" in result.stdout


def test_suppression_guard_rejects_file_level_ruff_suppression(tmp_path):
    planted = "# " + "ruff: " + "no" + "qa\nvalue = 1\n"
    (tmp_path / "planted.py").write_text(planted, encoding="utf-8")
    result = run_guard(tmp_path)
    assert result.returncode == 1
    assert "planted.py:1" in result.stdout
