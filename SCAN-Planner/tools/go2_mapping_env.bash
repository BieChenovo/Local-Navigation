#!/usr/bin/env bash
# Source in either Bash or zsh to load the ROS1 sensor/LIO/SCAN workspaces.
if [ -n "${ZSH_VERSION:-}" ]; then
    source /opt/ros/noetic/setup.zsh
    source /home/unitree/yichenwang/SCAN-Planner/devel/setup.zsh
else
    source /opt/ros/noetic/setup.bash
    source /home/unitree/yichenwang/SCAN-Planner/devel/setup.bash
fi
export CMAKE_PREFIX_PATH="/home/unitree/yichenwang/SCAN-Planner/devel:/home/unitree/yichenwang/elevator_lio_ws/devel:/home/unitree/drivers/hesai_ros1_ws/devel:/home/unitree/drivers/go2_imu_ros1_ws/devel:/opt/ros/noetic"
export ROS_PACKAGE_PATH="/home/unitree/yichenwang/SCAN-Planner/src:/home/unitree/yichenwang/elevator_lio_ws/src:/home/unitree/drivers/hesai_ros1_ws/src:/home/unitree/drivers/go2_imu_ros1_ws/src:/opt/ros/noetic/share"
export LD_LIBRARY_PATH="/home/unitree/yichenwang/elevator_lio_ws/devel/lib:/home/unitree/drivers/hesai_ros1_ws/devel/lib:/home/unitree/drivers/go2_imu_ros1_ws/devel/lib:${LD_LIBRARY_PATH:-}"
export PYTHONPATH="/home/unitree/yichenwang/elevator_lio_ws/devel/lib/python3/dist-packages:${PYTHONPATH:-}"

export ROS_HOME=/home/unitree/yichenwang/SCAN-Planner/runtime/ros_home
export ROS_LOG_DIR=/home/unitree/yichenwang/SCAN-Planner/runtime/logs/ros
