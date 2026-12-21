"""Pin launcher YAML to the single-sourced defaults.

orin_supervisor.yaml restates ORIN_DEFAULTS with a supervisor_
prefix and previously disagreed with it (pi_lease_timeout 2.0 vs
1.0, action_timeout 0.4 vs 0.5), so behavior depended on launch
path. YAML cannot import the constants, so this test is the pin:
edit one side without the other and it fails.
"""

from pathlib import Path

import yaml
from catbot_supervisor_orin.configuration import ORIN_DEFAULTS

from catbot_description import COMMAND_TIMEOUT_SECONDS

PROJECT_ROOT_DIR = Path(__file__).resolve().parents[1]
CONFIG = PROJECT_ROOT_DIR / "src/catbot_launcher/config"


def test_orin_supervisor_yaml_matches_orin_defaults():
    values = yaml.safe_load((CONFIG / "orin_supervisor.yaml").read_text())
    # scenarios.py strips the supervisor_ prefix except for run_id,
    # which it forwards under its full name; git_commit is the
    # ORIN_DEFAULTS name for supervisor_git_commit.
    special = {
        "supervisor_run_id": "supervisor_run_id",
        "supervisor_git_commit": "git_commit",
    }
    for key, value in values.items():
        assert key.startswith("supervisor_"), key
        name = special.get(key, key.removeprefix("supervisor_"))
        assert name in ORIN_DEFAULTS, key
        assert value == ORIN_DEFAULTS[name], key


def test_scenarios_command_timeout_matches_shared_constant():
    values = yaml.safe_load((CONFIG / "scenarios.yaml").read_text())
    assert values["command_timeout_seconds"] == COMMAND_TIMEOUT_SECONDS
