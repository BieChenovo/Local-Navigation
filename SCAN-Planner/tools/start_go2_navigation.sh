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
# A pre-rename planner ignores the executor's stamped /initial_path requests.
planner="$script_dir/../devel/lib/scan_planner/scan_planner_node"
if [[ ! -x "$planner" ]] || ! LC_ALL=C grep -aFq '/go2_navigation_executor' "$planner"; then
    echo "Missing or outdated scan_planner_node. Rebuild SCAN-Planner with catkin_make before launching." >&2
    exit 1
fi
# The Python subscriber and the C++ publisher must agree on the timed turn map.
clearance_message_id() {
    python3 - <<'PY'
import actionlib
from scan_planner.msg import TurnAction, TurnGoal, TurnClearance, GuardedPlan

TurnGoal().enable_motion
plan = GuardedPlan()
plan.requested_target, plan.occupied_goal_adjusted, plan.goal_backtrack_m
msg = TurnClearance()
msg.fusion_stamp, msg.check_started_stamp, msg.published_stamp
print(msg._md5sum)
PY
}
if ! clearance_md5=$(clearance_message_id) ||
   [[ ! "$clearance_md5" =~ ^[0-9a-f]{32}$ ]] ||
   ! LC_ALL=C grep -aFq '/scan_navigation/turn_clearance' "$planner" ||
   ! LC_ALL=C grep -aFq "$clearance_md5" "$planner"; then
    echo "Missing or outdated navigation messages or planner. Rebuild the personal SCAN-Planner workspace with catkin_make before launching." >&2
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
# A legacy executor can still subscribe to the same goals on this master.
conflicts = sorted(registered.intersection(set(sys.argv[1].splitlines()) | {'/go2_nav_guard'}))
if conflicts:
    sys.exit("Already registered on this master: " + ", ".join(conflicts)
             + ". Navigation launch cancelled to preserve the running nodes.")
PY
exec roslaunch "$launch_file" "$@"
