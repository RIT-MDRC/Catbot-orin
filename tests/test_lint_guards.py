"""Lint guards: suppression ban and ty baseline must catch violations."""

import sys
from pathlib import Path

from catbot_supervisor_orin.process import run_process

ROOT = Path(__file__).resolve().parents[1]
SCRIPT = ROOT / "scripts/check_no_inline_suppressions.py"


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


TY_SCRIPT = ROOT / "scripts/check_ty_baseline.py"


def write_baseline(path, entries):
    files = {"a.py": [{"rule": "x"}] * entries} if entries else {}
    path.write_text(
        '{"version": 0, "files": ' + str(files).replace("'", '"') + "}",
        encoding="utf-8",
    )


def run_ty_guard(current, base):
    return run_process(
        [sys.executable, str(TY_SCRIPT), str(current), str(base)],
        capture_output=True,
        text=True,
        check=False,
    )


def test_ty_baseline_guard_accepts_shrunk_baseline(tmp_path):
    current, base = tmp_path / "current.json", tmp_path / "base.json"
    write_baseline(current, 1)
    write_baseline(base, 2)
    result = run_ty_guard(current, base)
    assert result.returncode == 0
    assert "not growing" in result.stdout


def test_ty_baseline_guard_rejects_grown_baseline(tmp_path):
    current, base = tmp_path / "current.json", tmp_path / "base.json"
    write_baseline(current, 3)
    write_baseline(base, 2)
    result = run_ty_guard(current, base)
    assert result.returncode == 1
    assert "grew: 2 -> 3" in result.stderr


def test_ty_baseline_guard_accepts_introduction(tmp_path):
    current = tmp_path / "current.json"
    write_baseline(current, 5)
    result = run_ty_guard(current, tmp_path / "missing.json")
    assert result.returncode == 0
    assert "introduction" in result.stdout
