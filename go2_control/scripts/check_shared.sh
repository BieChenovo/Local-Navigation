#!/usr/bin/env bash
# Static deployment checks: no robot client construction, commands or launch.
set -eo pipefail
project_root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
if [[ $# == 0 ]]; then
  for ros_version in ros1 ros2; do
    env -i HOME="$HOME" USER="$(id -un)" PATH=/usr/bin:/bin LANG=C.UTF-8 \
      bash --noprofile --norc "$0" "$ros_version"
  done
  exit
fi
ros_version=$1
case $ros_version in ros1|ros2) ;; *) exit 2 ;; esac
source "$project_root/env/$ros_version.bash"
package="go2_contrl_$ros_version"
binary="$project_root/go2_contrl_${ros_version}_ws/install/lib/$package/cmdvel_relay"
test -x "$binary"
file "$binary"
dependencies=$(ldd -r "$binary" 2>&1)
echo "$dependencies"
if [[ $dependencies == *'not found'* || $dependencies == *'undefined symbol'* ]]; then
  echo 'Unresolved driver dependency.' >&2
  exit 1
fi
if [[ $dependencies != *"$project_root/sdk/lib/libddsc"* ]]; then
  echo 'Driver did not resolve its private DDS library.' >&2
  exit 1
fi
if [[ $ros_version == ros1 ]]; then
  rospack find "$package"
else
  ros2 pkg prefix "$package"
  python3 -c 'import rclpy; from ament_index_python.packages import get_package_prefix; print(get_package_prefix("rmw_fastrtps_cpp"))'
fi
echo "$ros_version: package discovery and ELF dependencies passed; robot execution NOT tested."
