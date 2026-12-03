#!/usr/bin/env bash
set -euo pipefail

usage() {
    cat <<'EOF'
Usage: sudo ./services/install.sh [--user USER] [--workspace PATH]

Install catbot-orin.service and enable it for the next boot, without starting it.
Also installs the narrow sudoers rule for the supervisor's ROS restart/reboot
services. Defaults: invoking non-root user (SUDO_USER) and this repository's
checkout. Reinstallation stops the service and replaces its installed files.
EOF
}

fail() {
    printf 'Error: %s\n' "$*" >&2
    exit 1
}

script_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)
workspace=$(cd -- "$script_dir/.." && pwd -P)
service_user=${SUDO_USER:-$(id -un)}
service_name=catbot-orin.service
unit_path=/etc/systemd/system/$service_name
environment_path=/etc/catbot-orin/environment
sudoers_path=/etc/sudoers.d/catbot-orin-system-control

while (( $# )); do
    case "$1" in
        --user)
            (( $# >= 2 )) || fail '--user requires a value'
            service_user=$2
            shift 2
            ;;
        --workspace)
            (( $# >= 2 )) || fail '--workspace requires a value'
            workspace=$2
            shift 2
            ;;
        -h|--help)
            usage
            exit 0
            ;;
        *) fail "Unknown option: $1" ;;
    esac
done

[[ $(uname -s) == Linux ]] || fail 'Installation requires Linux with systemd (run on Orin).'
(( EUID == 0 )) || fail 'Run this installer with sudo.'
for tool in python3 systemctl systemd-analyze runuser install visudo; do
    command -v "$tool" >/dev/null || fail "Required command is missing: $tool"
done
workspace=$(cd -- "$workspace" && pwd -P) || fail 'Workspace does not exist.'

stage_dir=$(mktemp -d)
trap 'rm -rf -- "$stage_dir"' EXIT

# Resolve the account and render data without shell evaluation or sed escaping.
python3 - "$script_dir" "$stage_dir" "$service_user" "$workspace" <<'PY'
import pathlib
import pwd
import re
import sys

source, destination = map(pathlib.Path, sys.argv[1:3])
username, workspace = sys.argv[3:5]
try:
    account = pwd.getpwnam(username)
except KeyError:
    sys.exit(f"Error: Service user does not exist: {username}")
if account.pw_uid == 0:
    sys.exit("Error: Choose a non-root service account with --user.")


def environment_value(value):
    if any(character in value for character in "\n\r\0"):
        sys.exit("Error: Paths must not contain newlines or NUL characters.")
    return value.replace("\\", "\\\\").replace('"', '\\"')


unit = (source / "catbot-orin.service").read_text()
# Numeric User= avoids interpreting account names as systemd specifiers.
unit = unit.replace("@SERVICE_USER@", str(account.pw_uid))
(destination / "catbot-orin.service").write_text(unit)
environment = (source / "environment").read_text()
environment = environment.replace("@WORKSPACE@", environment_value(workspace))
environment = environment.replace("@SERVICE_HOME@", environment_value(account.pw_dir))
(destination / "environment").write_text(environment)
# The sudoers rule names the account literally; only render plain usernames.
if not re.fullmatch(r"[a-z_][a-z0-9_-]*", username):
    sys.exit(f"Error: Service user name is not safe for a sudoers rule: {username}")
sudoers = (source / "catbot-orin.sudoers").read_text()
sudoers = sudoers.replace("@SERVICE_USER@", username)
(destination / "catbot-orin.sudoers").write_text(sudoers)
PY

# Validate before touching the existing service. Do not launch ROS during install.
# shellcheck disable=SC2016 # The child Bash expands $1, not the installer.
runuser -u "$service_user" -- /bin/bash -c \
    'test -r /opt/ros/humble/setup.bash && test -r "$1/install/setup.bash"' \
    _ "$workspace" || fail 'Service account must be able to read the ROS Humble and workspace setup files.'
systemd-analyze verify "$stage_dir/$service_name"
visudo -cf "$stage_dir/catbot-orin.sudoers" >/dev/null || fail 'Rendered sudoers rule is invalid.'
if ! load_state=$(systemctl show --property=LoadState --value "$service_name"); then
    [[ $load_state == not-found ]] || fail 'Cannot query the systemd service manager.'
fi
if [[ $load_state != not-found ]]; then
    systemctl stop "$service_name"
    systemctl disable "$service_name"
fi

# Only these three installed files belong to this installer. No backups are made.
rm -f -- "$unit_path" "$environment_path" "$sudoers_path"
install -d -m 0755 /etc/catbot-orin
install -m 0644 "$stage_dir/$service_name" "$unit_path"
install -m 0644 "$stage_dir/environment" "$environment_path"
install -m 0440 "$stage_dir/catbot-orin.sudoers" "$sudoers_path"
systemctl daemon-reload
# On a first install the unit has never been loaded, so reset-failed
# errors with "not loaded" — don't let that abort before enable.
systemctl reset-failed "$service_name" || true
systemctl enable "$service_name"

printf 'Installed %s for %s in %s. Enabled for next boot; not started.\n' \
    "$service_name" "$service_user" "$workspace"
printf 'Start now: %s/dev.sh start\n' "$script_dir"
