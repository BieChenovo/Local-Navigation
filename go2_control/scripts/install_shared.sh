#!/usr/bin/env bash
# Run as unitree. Copies into a NEW directory and builds; never starts a driver.
set -eo pipefail
if [[ $(id -un) != unitree ]]; then
  echo 'Run this command in a terminal logged in as unitree (no sudo needed).' >&2
  exit 1
fi
project_source=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
project_destination=/home/unitree/workspace/go2_control
if [[ -e $project_destination || -L $project_destination ]]; then
  echo "Refusing to overwrite existing $project_destination" >&2
  exit 1
fi
test -f "$project_source/third_party/unitree_sdk2/CMakeLists.txt"
umask 022
mkdir -p /home/unitree/workspace
mkdir "$project_destination"
rsync -rlt --exclude=/.git/ --exclude=/build/ --exclude=/sdk/ \
  --exclude='/go2_contrl_ros*_ws/build/' --exclude='/go2_contrl_ros*_ws/devel/' \
  --exclude='/go2_contrl_ros*_ws/install/' --exclude='/go2_contrl_ros*_ws/log/' \
  --exclude='/go2_contrl_ros*_ws/logs/' --exclude=/go2_contrl_ros1_ws/src/CMakeLists.txt \
  --exclude=__pycache__/ --exclude=.catkin_tools/ \
  "$project_source/" "$project_destination/"
bash "$project_destination/scripts/build_shared.sh"
chmod -R a+rX "$project_destination"
echo "Installed for shared read/run access: $project_destination"
echo 'No control process or service was started.'
