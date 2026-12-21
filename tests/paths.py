"""Shared filesystem roots for tests."""

from pathlib import Path

PROJECT_ROOT_DIR = Path(__file__).resolve().parents[1]
POLICY_ROOT_DIR = PROJECT_ROOT_DIR / "src/catbot_policy"
