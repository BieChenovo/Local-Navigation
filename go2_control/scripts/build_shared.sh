#!/usr/bin/env bash
# Build/install only. This script never launches a control node or SDK example.
set -eo pipefail
project_root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
sdk_source=${1:-"$project_root/third_party/unitree_sdk2"}
if [[ $(uname -m) != aarch64 || ! -f "$sdk_source/CMakeLists.txt" ]]; then
  echo 'Run on Go2 aarch64 with a complete unitree_sdk2 source snapshot.' >&2
  exit 1
fi
for distro in noetic foxy; do
  test -r "/opt/ros/$distro/setup.bash"
done
cmake -S "$sdk_source" -B "$project_root/build/sdk" \
  -DBUILD_EXAMPLES=OFF -DCMAKE_INSTALL_PREFIX="$project_root/sdk"
cmake --build "$project_root/build/sdk" --parallel 2
if ! cmake --install "$project_root/build/sdk" > "$project_root/build/sdk-install.log" 2>&1; then
  tail -n 60 "$project_root/build/sdk-install.log"
  exit 1
fi
echo "SDK installed privately to $project_root/sdk"

# Separate clean shells avoid mixing ROS1, ROS2 and personal DDS overlays.
for ros_version in ros1 ros2; do
  env -i HOME="$HOME" USER="$(id -un)" PATH=/usr/bin:/bin LANG=C.UTF-8 \
    bash --noprofile --norc "$project_root/scripts/build_one.sh" "$ros_version"
done
bash "$project_root/scripts/check_shared.sh"
