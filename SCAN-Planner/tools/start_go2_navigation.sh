#!/usr/bin/env bash
set -eo pipefail
script_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "$script_dir/go2_mapping_env.bash"
# Match the Go2-1 Noetic login environment, including in a reused SSH terminal.
export ROS_MASTER_URI=http://100.124.246.122:11311
export ROS_IP=100.124.246.122
unset ROS_HOSTNAME
echo "Navigation ROS master: $ROS_MASTER_URI"

mkdir -p "$ROS_HOME"
exec 9>"$ROS_HOME/go2_navigation.lock"
if ! flock -n 9; then
    echo "Another start_go2_navigation.sh is running." >&2
    exit 1
fi

launch_file="$script_dir/go2_navigation.launch"
if ! python3 -c 'from scan_planner.msg import GuardedPlan; p=GuardedPlan(); p.requested_target, p.occupied_goal_adjusted, p.goal_backtrack_m'; then
    echo "Missing or outdated GuardedPlan. Rebuild the personal SCAN-Planner workspace with catkin_make before launching." >&2
    exit 1
fi
planned_nodes=$(roslaunch --nodes "$launch_file" "$@")
python3 - "$planned_nodes" <<'PY'
import os
import socket
import sys

from rosgraph import Master

socket.setdefaulttimeout(3)
try:
    state = Master('/go2_navigation_preflight').getSystemState()
except ConnectionRefusedError:
    # roslaunch starts the local master when none is listening.
    sys.exit(0)
except Exception as exc:
    sys.exit(f"Cannot inspect ROS master {os.environ['ROS_MASTER_URI']}: {exc}")

registered = {name for group in state for _, names in group for name in names}
conflicts = sorted(registered.intersection(sys.argv[1].splitlines()))
if conflicts:
    sys.exit("Already registered on this master: " + ", ".join(conflicts)
             + ". Navigation launch cancelled to preserve the running nodes.")
PY
exec roslaunch "$launch_file" "$@"
