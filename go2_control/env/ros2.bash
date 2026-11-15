# Source this from a fresh Bash terminal; it does not start the driver.
if [[ -n ${ROS_DISTRO:-} && $ROS_DISTRO != foxy ]]; then
  echo 'Open a fresh terminal before loading ROS2 Foxy.' >&2
  return 1
fi
export GO2_CONTROL_ROOT=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
if [[ ! -f "$GO2_CONTROL_ROOT/go2_contrl_ros2_ws/install/local_setup.bash" ]]; then
  echo 'Build ROS2 first with scripts/build_shared.sh.' >&2
  return 1
fi
source /opt/ros/foxy/setup.bash
COLCON_CURRENT_PREFIX="$GO2_CONTROL_ROOT/go2_contrl_ros2_ws/install" \
  source "$GO2_CONTROL_ROOT/go2_contrl_ros2_ws/install/local_setup.bash"
export LD_LIBRARY_PATH="$GO2_CONTROL_ROOT/sdk/lib:${LD_LIBRARY_PATH:-}"
export CMAKE_PREFIX_PATH="$GO2_CONTROL_ROOT/sdk:${CMAKE_PREFIX_PATH:-}"
# Keep Foxy's ROS middleware separate from the SDK's bundled CycloneDDS ABI.
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
unset CYCLONEDDS_URI
