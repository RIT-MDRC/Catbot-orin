# shellcheck shell=bash
# Single ROS/DDS environment for the Orin: sourced by the systemd service
# (services/catbot-orin.service) and, interactively, from ~/.bashrc:
#
#   source <workspace>/services/ros_environment.bash
#
# Sanitized for git: no machine-specific paths are hard-coded. The workspace
# is $CATBOT_WORKSPACE when set (the service's EnvironmentFile sets it),
# otherwise the parent of this file's directory. Hosts default to the robot
# LAN addresses already used in scenarios.yaml / services/environment and
# can be overridden with CATBOT_ORIN_HOST / CATBOT_PI_HOST.

# Resolve the workspace without following a possibly-relative $0.
_ros_env_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)
export CATBOT_WORKSPACE="${CATBOT_WORKSPACE:-$(dirname -- "$_ros_env_dir")}"
unset _ros_env_dir

# ROS Humble underlay (required: fail the sourcing shell if it is missing).
# shellcheck disable=SC1091
source /opt/ros/humble/setup.bash || return 1

# DDS discovery: both robot hosts run discovery servers; every process is a
# super client so the Orin and Pi graphs discover each other through either.
export ROS_DISCOVERY_SERVER="${CATBOT_ORIN_HOST:-192.168.0.2}:11811;${CATBOT_PI_HOST:-192.168.0.3}:11811"
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export ROS_SUPER_CLIENT=TRUE

export PYTHONUNBUFFERED=1

# colcon_cd helper (interactive shells only in practice; harmless here).
if [[ -r /usr/share/colcon_cd/function/colcon_cd.sh ]]; then
    # shellcheck disable=SC1091
    source /usr/share/colcon_cd/function/colcon_cd.sh
    _colcon_cd_root="$CATBOT_WORKSPACE"
fi

# This workspace's overlay, when it has been built.
if [[ -r $CATBOT_WORKSPACE/install/local_setup.bash ]]; then
    # shellcheck disable=SC1091
    source "$CATBOT_WORKSPACE/install/local_setup.bash"
fi

# MuJoCo shared library from the rollout venv, for processes that load it
# directly. Added once, and only when the directory exists.
_mujoco_lib="$CATBOT_WORKSPACE/external/catbot_sim_rollout/.venv/lib/python3.14/site-packages/mujoco"
if [[ -d $_mujoco_lib && :$LD_LIBRARY_PATH: != *":$_mujoco_lib:"* ]]; then
    export LD_LIBRARY_PATH="$_mujoco_lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
fi
unset _mujoco_lib

# shortcut alias for dev.sh
alias dev="$CATBOT_WORKSPACE/services/dev.sh"
