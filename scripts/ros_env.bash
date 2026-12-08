# Load the ROS underlay for both colcon and simulation.sh.
xz_source_ros_underlay()
{
  local workspace_root
  workspace_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)" || return

  # -----------------------------------Custom--------------------
  # XZ_ROS_SETUP can select a complete external ROS environment.
  local ros_setup="${XZ_ROS_SETUP:-/opt/ros/humble/setup.bash}"
  if [[ ! -r "$ros_setup" ]]; then
    printf 'Cannot read ROS setup file %s. Install ROS 2 Humble or set XZ_ROS_SETUP.\n' "$ros_setup" >&2
    return 1
  fi
  source "$ros_setup" || return

  local local_setup="$workspace_root/.ros/humble/sysroot/opt/ros/humble/local_setup.bash"
  if [[ -z "${XZ_ROS_SETUP:-}" && -r "$local_setup" ]]; then
    source "$local_setup" || return
  fi
}

if xz_source_ros_underlay; then
  unset -f xz_source_ros_underlay
else
  unset -f xz_source_ros_underlay
  return 1
fi
