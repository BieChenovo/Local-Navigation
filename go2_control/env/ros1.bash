# Source this from a fresh Bash terminal; it does not start the driver.
if [[ -n ${ROS_DISTRO:-} && $ROS_DISTRO != noetic ]]; then
  echo 'Open a fresh terminal before loading ROS1 Noetic.' >&2
  return 1
fi
export GO2_CONTROL_ROOT=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
if [[ ! -f "$GO2_CONTROL_ROOT/go2_contrl_ros1_ws/install/setup.bash" ]]; then
  echo 'Build ROS1 first with scripts/build_shared.sh.' >&2
  return 1
fi
source /opt/ros/noetic/setup.bash
_CATKIN_SETUP_DIR="$GO2_CONTROL_ROOT/go2_contrl_ros1_ws/install" \
  source "$GO2_CONTROL_ROOT/go2_contrl_ros1_ws/install/setup.bash" --extend
export LD_LIBRARY_PATH="$GO2_CONTROL_ROOT/sdk/lib:${LD_LIBRARY_PATH:-}"
export CMAKE_PREFIX_PATH="$GO2_CONTROL_ROOT/sdk:${CMAKE_PREFIX_PATH:-}"
# The SDK binds to the launch parameter network_interface (eth10 by default).
unset CYCLONEDDS_URI
