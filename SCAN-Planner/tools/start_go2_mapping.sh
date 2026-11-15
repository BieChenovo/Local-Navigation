#!/usr/bin/env bash
set -e
source /home/unitree/yichenwang/SCAN-Planner/tools/go2_mapping_env.bash
exec roslaunch /home/unitree/yichenwang/SCAN-Planner/tools/go2_hesai_mapping.launch "$@"
