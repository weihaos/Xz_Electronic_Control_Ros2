#!/usr/bin/env bash
set -e

workspace_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
workspace_setup="$workspace_root/install/local_setup.bash"
if [[ ! -r "$workspace_setup" ]]; then
  printf 'Workspace setup file is missing. Build the workspace before running simulation.sh.\n' >&2
  exit 1
fi

source "$workspace_root/scripts/ros_env.bash"
source "$workspace_setup"
cd -- "$workspace_root"
exec ros2 launch swerve_effort_controller simulation.launch.py "$@"
