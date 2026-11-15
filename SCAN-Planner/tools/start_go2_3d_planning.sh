#!/usr/bin/env bash
set -eo pipefail
script_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "$script_dir/go2_mapping_env.bash"
set -u
# A separate master prevents existing controllers from seeing planning output.
export ROS_MASTER_URI=http://127.0.0.1:11334
export ROS_HOSTNAME=127.0.0.1
unset ROS_IP
python3 -c 'import socket; s=socket.socket(); s.bind(("127.0.0.1",11334)); s.close()'
exec roslaunch -p 11334 "$script_dir/go2_hesai_mapping.launch" navi_mode:=3 "$@"
