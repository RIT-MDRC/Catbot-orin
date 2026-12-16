#!/usr/bin/env bash
set -euo pipefail

usage() {
    cat <<'EOF'
Usage: ./services/build.sh [options]

Build the catbot-orin workspace (this repository's checkout) on the Orin,
hardened against the build failures seen on the machine. Safe to re-run:
unchanged packages are skipped by colcon, and the build stamp is only
written after a verified successful build.

Options:
  --pull [REF]        Fetch and check out REF first (default: the current
                      branch's upstream), then update submodules to the
                      recorded gitlinks. Without --pull the build never
                      touches the network or the working tree.
  --packages "A B"    Build only these packages (colcon --packages-select).
  --jobs N            Parallel build workers (default 4; the Orin's RAM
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
and verifies the core packages resolve, then repairs the rollout venv's
mujoco overlay if present.
EOF
}

fail() {
    printf 'Error: %s\n' "$*" >&2
    exit 1
}

note() {
    printf '==> %s\n' "$*"
}

script_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)
workspace=$(cd -- "$script_dir/.." && pwd -P)

pull=0
pull_ref=''
packages=''
jobs=4
full_clean=0
allow_running=0
fix_rollout=1
min_free_gb=5

while (( $# )); do
    case "$1" in
        --pull)
            pull=1
            if (( $# >= 2 )) && [[ $2 != --* ]]; then
                pull_ref=$2
                shift 2
            else
                shift
            fi
            ;;
        --packages)
            (( $# >= 2 )) || fail '--packages requires a value'
            packages=$2
            shift 2
            ;;
        --jobs)
            (( $# >= 2 )) || fail '--jobs requires a value'
            jobs=$2
            shift 2
            ;;
        --full-clean) full_clean=1; shift ;;
        --allow-running) allow_running=1; shift ;;
        --no-fix-rollout) fix_rollout=0; shift ;;
        --min-free-gb)
            (( $# >= 2 )) || fail '--min-free-gb requires a value'
            min_free_gb=$2
            shift 2
            ;;
        -h|--help)
            usage
            exit 0
            ;;
        *) fail "Unknown option: $1" ;;
    esac
done

# --- Preflight ---------------------------------------------------------------

(( EUID != 0 )) || fail 'Run as the normal workspace user, not root: root-owned build/install trees cannot be written by the service account.'
[[ -z ${VIRTUAL_ENV:-} ]] || fail "A Python venv is active ($VIRTUAL_ENV). Deactivate it: ROS Humble must build with the system Python 3.10, not the simulation Python."
[[ -r /opt/ros/humble/setup.bash ]] || fail 'ROS Humble is not installed (/opt/ros/humble/setup.bash missing).'
command -v colcon >/dev/null || fail 'colcon is missing (python3-colcon-common-extensions).'
# Symlink installs (colcon_defaults.yaml) run each ament_python package's
# setup.py develop, and colcon undoes a previous develop install with
# --uninstall on rebuilds. setuptools 80+ dropped those develop options,
# so the system Python must stay on the pinned setuptools (< 80); an
# unpinned ~/.local setuptools (84.x) shadows apt's and breaks every
# rebuild with "option --uninstall not recognized".
python3 - <<'PYEOF' || fail 'setuptools for the system Python lacks the legacy develop --uninstall/--editable options (setuptools 80+). Pin it first: /usr/bin/python3 -m pip install --user "setuptools==68.1.2", then re-run.'
from setuptools import __version__
from setuptools.command.develop import develop

options = {name.rstrip('=') for name, _, _ in develop.user_options}
assert {'uninstall', 'editable'} <= options, __version__
PYEOF
cd -- "$workspace"

# Single-instance lock; released when this process exits for any reason.
exec 9>"$workspace/.build.lock"
flock -n 9 || fail 'Another build is already running in this workspace.'

if command -v systemctl >/dev/null && systemctl is-active --quiet catbot-orin.service; then
    (( allow_running )) || fail 'catbot-orin.service is active and a rebuild rewrites the install tree under the live nodes. Stop it (./services/dev.sh stop) or pass --allow-running.'
    note 'WARNING: building while catbot-orin.service is active (--allow-running).'
fi

free_kb=$(df -Pk -- "$workspace" | awk 'NR==2 {print $4}')
(( free_kb >= min_free_gb * 1024 * 1024 )) || fail "Only $(( free_kb / 1024 / 1024 )) GiB free in $workspace; builds need at least ${min_free_gb} GiB. Check recordings and old build trees."

# --- Source update (optional) ------------------------------------------------

if (( pull )); then
    note 'Fetching and updating sources...'
    git fetch --prune origin
    if [[ -n $pull_ref ]]; then
        git checkout -- "$pull_ref" 2>/dev/null || git checkout -B "$pull_ref" "origin/$pull_ref"
    else
        git pull --ff-only
    fi
fi
# Submodules always go to the recorded gitlinks; a drifted submodule checkout
# (e.g. a hand-bumped pin) silently builds the wrong common otherwise.
git submodule update --init --recursive
head_sha=$(git rev-parse HEAD)
common_sha=$(git -C external/catbot-common rev-parse HEAD)
note "Building $workspace at $head_sha (catbot-common $common_sha)"

# --- Package map ---------------------------------------------------------------

# package name -> source dir, from package.xml under src/ and the catbot-common
# submodule's src/ (the symlinked packages). Used by the targeted cleans.
declare -A pkg_src=()
while IFS= read -r manifest; do
    pkg_dir=$(dirname -- "$manifest")
    pkg_name=$(basename -- "$pkg_dir")
    pkg_src[$pkg_name]=$pkg_dir
done < <(find src external/catbot-common/src -name package.xml -not -path '*/.*' 2>/dev/null | sort)

clean_package() {
    local pkg=$1
    if [[ -d build/$pkg || -d install/$pkg ]]; then
        note "Cleaning stale build/install for $pkg ($2)"
        rm -rf -- "build/$pkg" "install/$pkg"
    fi
}

# --- Targeted cleans -----------------------------------------------------------

if (( full_clean )); then
    note 'Full clean: removing build/ and install/'
    rm -rf -- build install
else
    # 1. Dangling symlinks in install/: a source file deleted upstream (e.g.
    #    operator-controls.json at 0f2843d) leaves a dead link that
    #    breaks launches and calibration loads. Clean the owning package.
    if [[ -d install ]]; then
        while IFS= read -r link; do
            rel=${link#install/}
            clean_package "${rel%%/*}" 'dangling install symlink'
        done < <(find install -xtype l 2>/dev/null)
    fi
    # 2. CMake cache pointing at a different source path: colcon/CMake cache
    #    the source directory, so a moved checkout or a build that used
    #    external --base-paths poisons every later build of that package.
    for cache in build/*/CMakeCache.txt; do
        [[ -f $cache ]] || continue
        pkg=$(basename -- "$(dirname -- "$cache")")
        expected=${pkg_src[$pkg]:-}
        [[ -n $expected ]] || continue
        cached=$(grep -m1 '^CMAKE_HOME_DIRECTORY:INTERNAL=' "$cache" | cut -d= -f2- || true)
        if [[ -n $cached && $cached != "$workspace/$expected" ]]; then
            clean_package "$pkg" "CMake cache source path is $cached"
        fi
    done
    # 3. Packages whose files were deleted since the last successful build
    #    (the stamp records its HEAD), even if no symlink dangled.
    stamp=$workspace/install/.catbot-build-stamp
    if [[ -r $stamp ]]; then
        last_sha=$(awk -F= '$1=="head" {print $2}' "$stamp")
        if [[ -n $last_sha && $last_sha != "$head_sha" ]] && git cat-file -e "$last_sha^{commit}" 2>/dev/null; then
            while IFS= read -r deleted; do
                dir=$(dirname -- "$deleted")
                while [[ $dir != '.' && $dir != '/' ]]; do
                    if [[ -f $dir/package.xml ]]; then
                        clean_package "$(basename -- "$dir")" 'files deleted since last build'
                        break
                    fi
                    dir=$(dirname -- "$dir")
                done
            done < <(git diff --name-only --diff-filter=D "$last_sha" "$head_sha" -- src external/catbot-common/src 2>/dev/null)
        fi
    fi
fi

# The cleans above delete install/<pkg> dirs, but a shell that had this
# workspace sourced still lists them in the prefix-path variables it
# handed us, and colcon warns once per missing entry at startup
# (colcon_ros.prefix_path: "The path ... doesn't exist"). Drop entries
# that no longer exist; existing entries keep their order, so selective
# builds can still resolve already-installed sibling packages.
prune_missing_prefix_paths() {
    local var entry joined
    local -a kept=()
    for var in AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH; do
        [[ -n ${!var:-} ]] || continue
        kept=()
        while IFS= read -r entry; do
            if [[ -n $entry && -d $entry ]]; then
                kept+=("$entry")
            fi
        done <<< "${!var//:/$'\n'}"
        joined=$(IFS=:; echo "${kept[*]:-}")
        if [[ -n $joined ]]; then
            export "$var=$joined"
        else
            unset "$var"
        fi
    done
}

# --- Build ---------------------------------------------------------------------

log_dir=$workspace/log/catbot-build
mkdir -p -- "$log_dir"
build_log=$log_dir/build-$(date +%Y%m%d-%H%M%S).log
note "Building (log: $build_log)"

# ROS setup.bash references unset variables (AMENT_TRACE_SETUP_FILES on
# line 8), which is fatal under this script's `set -u`; the verify block
# below already sources it with `set +u` for the same reason.
set +u
# shellcheck disable=SC1091
source /opt/ros/humble/setup.bash
set -u
prune_missing_prefix_paths
pyver=$(python3 -c 'import sys; print("%d.%d" % sys.version_info[:2])')
[[ $pyver == 3.10 ]] || note "WARNING: building with Python $pyver, not the ROS Humble 3.10 ABI."

# Build mode comes from colcon_defaults.yaml (symlink-install: true,
# which needs the pinned setuptools < 80 preflighted above). Do NOT pass
# --cmake-args here: CLI flags override the defaults file, so
# --cmake-args would drop its Nitros disable
# (-DCMAKE_DISABLE_FIND_PACKAGE_isaac_ros_common=TRUE) and re-link GXF.
colcon_args=(build --parallel-workers "$jobs")
if [[ -n $packages ]]; then
    # shellcheck disable=SC2206 # intentional word splitting of the list
    colcon_args+=(--packages-select $packages)
fi

started=$SECONDS
set +e
colcon "${colcon_args[@]}" 2>&1 | tee "$build_log"
build_rc=${PIPESTATUS[0]}
set -e
if (( build_rc != 0 )); then
    failed=$(grep -oE 'Failed   <<< [^ ]+' "$build_log" | awk '{print $3}' | paste -sd' ' - || true)
    fail "colcon build failed (exit $build_rc)${failed:+ — failed package(s): $failed}. Full log: $build_log. The build stamp was not updated; fix and re-run (completed packages are skipped)."
fi
note "Build finished in $(( SECONDS - started ))s."

# --- Verify --------------------------------------------------------------------

[[ -r install/setup.bash ]] || fail 'install/setup.bash missing after build.'
verify_out=$(
    set +u
    # shellcheck disable=SC1091
    source /opt/ros/humble/setup.bash
    # shellcheck disable=SC1091
    source "$workspace/install/setup.bash"
    ros2 pkg list 2>/dev/null
)
for required in catbot_launcher catbot_policy catbot_supervisor catbot_supervisor_orin catbot_interfaces catbot_sim; do
    grep -qx "$required" <<<"$verify_out" || fail "Package $required does not resolve from the new install tree."
done
if [[ -d install ]] && find install -xtype l -print -quit 2>/dev/null | grep -q .; then
    fail 'Dangling symlinks remain in install/ after the build; re-run (the targeted clean will remove the owning packages) or use --full-clean.'
fi
note 'Install tree verified: core packages resolve, no dangling symlinks.'

# --- Rollout venv MuJoCo overlay repair -----------------------------------------
# mjviser in the rollout lock pulls mujoco-core 4.x, which installs INTO the
# same site-packages/mujoco/ directory as mujoco 3.11 and breaks mujoco-warp
# (MjModel.nflexevpair removed). uv sync resurrects the overlay, so re-pin
# mujoco 3.11 into the venv after any build that may have re-synced it.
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

# --- Stamp and log pruning -------------------------------------------------------

{
    printf 'head=%s\n' "$head_sha"
    printf 'catbot=%s\n' "$catbot_sha"
    printf 'built_at=%s\n' "$(date --iso-8601=seconds)"
    printf 'jobs=%s\n' "$jobs"
    printf 'packages=%s\n' "${packages:-all}"
} > install/.catbot-build-stamp
# shellcheck disable=SC2012 # filenames here are script-generated timestamps
ls -1t "$log_dir"/build-*.log 2>/dev/null | tail -n +11 | xargs -r rm -f --
note "Done. Build stamp: head $head_sha, catbot-common $common_sha."
