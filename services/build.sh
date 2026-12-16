#!/usr/bin/env bash
# Orin workspace build entry point.
#
# Thin profile wrapper: the build logic lives in catbot-common's
# tools/build-core.sh (sourced from the pinned submodule); this
# file sets only the Orin profile, the service guard, and the
# rollout venv MuJoCo overlay repair. Build mode stays governed
# by colcon_defaults.yaml.

script_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)
workspace=$(cd -- "$script_dir/.." && pwd -P)

BUILD_WORKSPACE=$workspace
BUILD_CORE_PACKAGES=(
    catbot_launcher
    catbot_policy
    catbot_supervisor
    catbot_supervisor_orin
    catbot_interfaces
    catbot_sim
)
BUILD_VALIDATE_NUMBERS=0
BUILD_VENV_FIRST=0
BUILD_REQUIRE_FLOCK_PGREP=0
BUILD_DISK_VALIDATE=0
BUILD_PULL_FF_ALWAYS=0
BUILD_PULL_NOTE='Fetching and updating sources...'
BUILD_SUBMODULE_RECURSIVE=1
BUILD_PACKAGE_ROOTS=(src external/catbot-common/src)
BUILD_PACKAGE_NAME_FROM_XML=0
BUILD_DEDUPE_CLEANS=0
BUILD_JOBS_ALWAYS_PASS=1
BUILD_VERIFY_MODE=list
BUILD_STAMP_PARTIAL=write
BUILD_LOG_PRUNE=1
BUILD_FINAL_NOTE=none
BUILD_PYTHON=python3
BUILD_ROOT_FAIL_MSG='Run as the normal workspace user, not root: root-owned build/install trees cannot be written by the service account.'
BUILD_VENV_FAIL_MSG="A Python venv is active (${VIRTUAL_ENV:-}). Deactivate it: ROS Humble must build with the system Python 3.10, not the simulation Python."
# Symlink installs run each ament_python package's setup.py
# develop, and colcon undoes a previous develop install with
# --uninstall on rebuilds. setuptools 80+ dropped those options,
# so the system Python stays on the pinned setuptools (< 80); an
# unpinned ~/.local setuptools (84.x) shadows apt's and breaks
# every rebuild with "option --uninstall not recognized".
BUILD_SETUPTOOLS_FAIL_MSG='setuptools for the system Python lacks the legacy develop --uninstall/--editable options (setuptools 80+). Pin it first: /usr/bin/python3 -m pip install --user "setuptools==68.1.2", then re-run.'
BUILD_USAGE='Usage: ./services/build.sh [options]

Build the catbot-orin workspace (this repository'\''s checkout) on the Orin,
hardened against the build failures seen on the machine. Safe to re-run:
unchanged packages are skipped by colcon, and the build stamp is only
written after a verified successful build.

Options:
  --pull [REF]        Fetch and check out REF first (default: the current
                      branch'\''s upstream), then update submodules to the
                      recorded gitlinks. Without --pull the build never
                      touches the network or the working tree.
  --packages "A B"    Build only these packages (colcon --packages-select).
  --jobs N            Parallel build workers (default 4; the Orin'\''s RAM
                      cannot sustain a full parallel C++ build).
  --full-clean        Delete build/ and install/ before building.
  --allow-running     Build while catbot-orin.service is active. Dangerous:
                      a rebuild rewrites the install tree under the live nodes.
  --no-fix-rollout    Skip the rollout venv MuJoCo overlay repair.
  --min-free-gb N     Require this much free disk before building (default 5).
  -h, --help          Show this help.

Guards and repairs, in order: single-instance lock; refuses to run as root
(root-owned build trees break the service account); refuses to build inside
a Python venv (ROS Humble needs the system Python 3.10); refuses while the
robot service is active; disk-space preflight; submodule init/update to the
recorded pins; per-package clean for packages with dangling install
symlinks (deleted source files) or a CMake cache pointing at a different
source path; pruning of prefix-path entries the cleans left dangling, so
colcon does not warn about them; after the build, sources the new install
and verifies the core packages resolve, then repairs the rollout venv'\''s
mujoco overlay if present. Shared build logic:
external/catbot-common/tools/build-core.sh.'

fix_rollout=1

build_parse_extra_arg() {
    case $1 in
        --no-fix-rollout)
            fix_rollout=0
            BUILD_EXTRA_SHIFT=1
            ;;
        *)
            return 1
            ;;
    esac
}

build_running_guard() {
    if command -v systemctl >/dev/null && systemctl is-active --quiet catbot-orin.service; then
        (( allow_running )) || fail 'catbot-orin.service is active and a rebuild rewrites the install tree under the live nodes. Stop it (./services/dev.sh stop) or pass --allow-running.'
        note 'WARNING: building while catbot-orin.service is active (--allow-running).'
    fi
}

build_building_note() {
    note "Building $workspace at $head_sha (catbot-common $common_sha)"
}

# Rollout venv MuJoCo overlay repair. mjviser in the rollout lock
# pulls mujoco-core 4.x, which installs INTO the same
# site-packages/mujoco/ directory as mujoco 3.11 and breaks
# mujoco-warp (MjModel.nflexevpair removed). uv sync resurrects
# the overlay, so re-pin mujoco 3.11 into the venv after any build
# that may have re-synced it.
build_post_verify() {
    local rollout_py mj_version
    rollout_py=$workspace/external/catbot_sim_rollout/.venv/bin/python
    if (( fix_rollout )) && [[ -x $rollout_py ]]; then
        mj_version=$("$rollout_py" -c 'import mujoco; print(mujoco.__version__)' 2>/dev/null || echo 'unimportable')
        if [[ $mj_version == 4.* || $mj_version == 'unimportable' ]]; then
            note "Repairing rollout venv MuJoCo overlay (found: $mj_version)..."
            command -v uv >/dev/null || fail 'Rollout venv has the MuJoCo overlay but uv is missing to repair it; fix manually or pass --no-fix-rollout.'
            uv pip install --python "$rollout_py" 'mujoco==3.11.0'
            mj_version=$("$rollout_py" -c 'import mujoco; print(mujoco.__version__)')
            [[ $mj_version == 3.11.* ]] || fail "Rollout venv mujoco is $mj_version after repair, expected 3.11.x."
            note "Rollout venv mujoco pinned to $mj_version. Run the venv python directly afterwards; 'uv run' re-syncs and restores the overlay."
        else
            note "Rollout venv mujoco OK ($mj_version)."
        fi
    fi
}

# Fresh-clone bootstrap: check out the pinned catbot-common first
# if the core is not present yet. No-op when it already is.
core=$workspace/external/catbot-common/tools/build-core.sh
for arg in "$@"; do
    case $arg in
        -h|--help) printf '%s\n' "$BUILD_USAGE"; exit 0 ;;
    esac
done
if [[ ! -r $core ]]; then
    git -C "$workspace" submodule update --init external/catbot-common ||
        { printf 'Error: could not check out external/catbot-common at its pinned commit. Check network access, then run: git submodule update --init external/catbot-common\n' >&2; exit 1; }
fi
# shellcheck disable=SC1090
source "$core"

if [[ ${BASH_SOURCE[0]} == "$0" ]]; then
    build_main "$@"
    note "Done. Build stamp: head $head_sha, catbot-common $common_sha."
fi
