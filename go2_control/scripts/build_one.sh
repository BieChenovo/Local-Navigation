#!/usr/bin/env bash
set -eo pipefail
project_root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
case ${1:-} in
  ros1)
    source /opt/ros/noetic/setup.bash
    export CMAKE_PREFIX_PATH="$project_root/sdk:$CMAKE_PREFIX_PATH"
    catkin_make -C "$project_root/go2_contrl_ros1_ws" install -j2 -l2 \
      -DPYTHON_EXECUTABLE=/usr/bin/python3 -DCMAKE_BUILD_TYPE=Release \
      -DCMAKE_INSTALL_PREFIX="$project_root/go2_contrl_ros1_ws/install"
    ;;
  ros2)
    source /opt/ros/foxy/setup.bash
    export CMAKE_PREFIX_PATH="$project_root/sdk:$CMAKE_PREFIX_PATH"
    export MAKEFLAGS=-j2
    cd "$project_root/go2_contrl_ros2_ws"
    colcon build --merge-install --executor sequential --packages-select go2_contrl_ros2 \
      --cmake-args -DCMAKE_BUILD_TYPE=Release
    test -x install/lib/go2_contrl_ros2/cmdvel_relay
    ;;
  *) echo 'Usage: build_one.sh ros1|ros2' >&2; exit 2 ;;
esac
