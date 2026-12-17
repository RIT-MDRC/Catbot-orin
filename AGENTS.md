# Catbot Orin deployment

## Ownership and dependencies

This repository owns scenario launch/orchestration, sensing and diagnostics,
remote Pi-supervisor startup, ROS simulation/kinematics bridges, the Orin
supervisor node (`src/catbot_supervisor_orin`), and policy
deployment/inference (`src/catbot_policy`, moved here from Catbot 2026-12-11;
policy always runs on the Orin — Pi-hosted policy scenarios were removed).
`external/catbot-common` is a pinned Git submodule providing messages, the
shared hardware description, and the supervisor core. Foundation and the Pi
supervisor node live in Catbot and are not in this workspace. Inspect nested
status and gitlinks before editing or updating submodules; preserve existing
edits. CI checks out the gitlink commit, not the submodule's configured
branch tip. Pin rule: bump catbot-common in both machine repos when common
changes; Orin-only changes need no cross-repo PR.

`src/catbot_description`, `src/catbot_interfaces`, and `src/catbot_supervisor`
(core) link to those packages in `external/catbot-common`;
`src/catbot_policy` and `src/catbot_supervisor_orin` are real packages owned
here. Keep one source copy of each and use normal colcon discovery from this
workspace root in deployment. Do not bypass these links with external
`--base-paths` in a shared build directory: CMake caches the source path,
including this choice. The one exception is CI's ROS job, which adds the Pi
supervisor and foundation from the test-only Catbot checkout for pair tests.

`external/catbot_sim_rollout` is a separately pinned simulation worker whose uv
dependency pins a training revision. It does not automatically use the sibling
`catbot_mujoco` working tree. Check the worker and policy/run artifacts actually
selected by the scenario before changing their dependencies.

## Deployment boundaries

- ROS Humble adapters use its Python 3.10 ABI. CPU inference and simulation use
  separate Python 3.14 environments; Jetson CUDA inference uses a separately
  provisioned environment. Do not combine them or move ROS to the training Python.
- Physical and simulated paths share named actuator commands and policy feedback.
  Preserve units, coordinate frames, sparse-command atomic validation, timeout
  behavior, and contract/model validation across both paths.
- Use the authoritative fixture at `external/Catbot/tests/fixtures/contract.json`
  from the test-only Catbot checkout (CI actions/checkout at dev, gitignored,
  never a submodule); do not create an Orin copy. Coordinate shared interface
  changes in catbot-common first. The legacy `default_mapping.json` is owned
  by `catbot_description` in catbot-common so the Pi gate can resolve it
  without a policy package.
- Pi launch defaults live on the Pi; the Orin forwards explicit
  `rpi_*` overrides only. `catbot_supervisor_orin/pi_launch_arguments.py`
  is the override name contract (no values); update it only when a Pi
  launch argument is added, removed, or renamed.
- Scenario defaults live in `src/catbot_launcher/config/scenarios.yaml`; trace
  launch and remote overrides before changing placement or paths. Policy selection
  uses local prepared artifacts. Download/preparation may mutate the selected
  worker's dependency/lock; it is not a read-only compatibility check.

## Required verification

Read `.github/workflows/policy.yml` and `tests/README.md` before changing code.
Run its complete required checks against the intended combined tree:

- `unit`: the policy suite (`src/catbot_policy/test`, floors `runtime.py` 92%,
  `deployment.py` 90%) and Orin's non-ROS suite plus
  `src/catbot_supervisor_orin/test` from this root using
  `uv run --locked --project tests` (the Python 3.14 policy-test project
  moved here with the package). Foundation and supervisor-core suites run in
  Catbot and catbot-common CI.
- Keep separate coverage floors of 51% for `catbot_launcher/scenarios.py` and
  95% for each listed `catbot_sim` worker/supervisor/mapping/config/remote/bridge
  module. Use the live workflow's module list and commands.
- `ros`: build the shared catbot-common packages, policy, Orin supervisor,
  and the simulation/launcher packages in Humble (plus Pi supervisor and
  foundation from the test-only Catbot checkout, for pair tests only) and
  run the required scenario, diagnostics, policy-smoke, and supervisor-gate
  ROS tests. Disable pytest
  plugin autoload as the workflow specifies; unavailable ROS must not silently skip.

Do not lower floors or weaken checks to obtain green results. Report the exact
unverified job when its environment is unavailable. Unit/ROS CI with fake workers
does not establish SSH, ZED hardware recovery, CUDA parity, or physical calibration.

Use the `catbot-workspace` skill when available for cross-project compatibility
validation. When publishing coordinated changes is in scope, publish dependency
commits before recording their gitlinks here. Verify final CI against those exact
pins; a passing sibling checkout alone does not validate this consumer.
