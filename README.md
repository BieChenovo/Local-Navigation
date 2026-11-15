# Go2-1 局部导航

ROS1 Noetic 下的 SCAN-Planner mode 3 导航。上层输入当前 `world` 坐标系中的地面/踏面 XYZ，系统生成三维机身轨迹，最终输出前后、横移和偏航速度。

```text
Hesai LiDAR + Go2 IMU → Elevator-LIO → SCAN-Planner → 闭环跟踪器
上层 XYZ → go2_nav_guard → /initial_path → SCAN-Planner
跟踪速度 → go2_nav_guard → Go2 SDK（实机）
跟踪速度 → /scan_navigation/shadow_cmd_vel（影子）
```

| 目录 | 用途 |
| --- | --- |
| `SCAN-Planner/` | 规划、轨迹跟踪、nav_guard、启动脚本与测试 |
| `elevator_lio_ws/` | 个人 LIO 工作区，ROS 包为 `lio` |
| `go2_control/` | 控制接口参考源码，当前导航不启动它 |

## 部署与编译

环境：Ubuntu 20.04、ROS1 Noetic、Jetson Orin NX、Hesai XT16 和 Go2 机身 IMU。需要 catkin、Eigen3、PCL、OpenCV、Armadillo、yaml-cpp、TBB、Qt5、NumPy，以及 Noetic 的 pcl_ros、cv_bridge、RViz、robot_state_publisher、xacro、foxglove_bridge 等依赖。

启动配置使用以下固定路径；当前 Go2-1 已部署，更新时保留个人目录中的现有改动。新部署把本目录中的 `SCAN-Planner/` 和 `elevator_lio_ws/` 分别复制到下表位置，再编译。

| 组件 | 路径 |
| --- | --- |
| SCAN | `/home/unitree/yichenwang/SCAN-Planner` |
| LIO | `/home/unitree/yichenwang/elevator_lio_ws` |
| Hesai 驱动（外部依赖） | `/home/unitree/drivers/hesai_ros1_ws` |
| Go2 IMU 驱动（实验室提供） | `/home/unitree/drivers/go2_imu_ros1_ws` |
| Unitree Python SDK（外部依赖） | `/home/unitree/unitree_sdk2_python`，包含可用的 CycloneDDS 依赖 |

驱动分别发布 `/lidar_points` 和 `/go2/imu`，SDK 使用网卡 `eth10`。日常 ROS master 为 `http://100.124.246.122:11311`。换设备时，须调整 `SCAN-Planner/tools/` 中环境与启动文件的路径、IP，以及 `go2_nav_guard.py` 的 SDK 路径和网卡。

在 Go2 的 Bash 终端编译：

```bash
source /opt/ros/noetic/setup.bash
source /home/unitree/drivers/hesai_ros1_ws/devel/setup.bash
source /home/unitree/drivers/go2_imu_ros1_ws/devel/setup.bash
cd /home/unitree/yichenwang/elevator_lio_ws
catkin_make -DCMAKE_BUILD_TYPE=Release -j2 -l2
source devel/setup.bash
cd /home/unitree/yichenwang/SCAN-Planner
catkin_make -DCMAKE_BUILD_TYPE=Release -j2 -l2
```

LIO 生效配置为 `src/Elevator-LIO/yaml/root_config.yaml` → `sensors/xt16.yaml` + `runtime/mapping.yaml` + `logging/default.yaml`。当前近距过滤 `blind=0.3 m`，电梯模式关闭，ikd-tree 点云发布关闭；内部地图匹配仍工作。外参对应当前传感器安装。

## 公共操作：终端②与目标坐标

两个终端均 SSH 登录 Go2。按下方任选方案启动终端①后，在终端②加载环境，以下命令兼容 Bash/zsh：

```bash
source /home/unitree/yichenwang/SCAN-Planner/tools/go2_mapping_env.bash
export ROS_MASTER_URI=http://100.124.246.122:11311
export ROS_IP=100.124.246.122
unset ROS_HOSTNAME
rosparam get /scan_planner_node/fsm/navi_mode
rosparam get /go2_nav_guard/enable_motion
rostopic echo -n 1 /LIO/odom_vehicle/pose/pose
```

`navi_mode` 应为 `3`。`/LIO/odom_vehicle` 是机身位姿；目标使用点云中的地面/踏面 XYZ，单位米。系统自动给目标 Z 加 `0.4 m` 机身高度。例如踏面 `z=-0.07` 对应机身目标 `z=0.33`。LIO 重启后需按新的 `world` 重新选点，地面不一定为 Z=0。

将 `X/Y/Z` 替换为实际数字后发布一次：

```bash
rostopic pub -1 /scan_navigation/goal geometry_msgs/PoseStamped \
"{header: {stamp: now, frame_id: world}, pose: {position: {x: X, y: Y, z: Z}, orientation: {w: 1.0}}}"
```

同一命令用于下面两种方案。**`enable_motion=true` 时，有效目标通过检查后自动执行，不需要调用 `/scan_navigation/execute`。**

## 方案一：影子实验

终端①：

```bash
cd /home/unitree/yichenwang/SCAN-Planner
bash tools/start_go2_navigation.sh enable_motion:=false
```

该入口启动雷达、IMU、LIO、SCAN、跟踪器和 Foxglove，输出候选速度但不接通 SDK。终端②按公共操作确认 `enable_motion=false`，发送目标，再查看速度：

```bash
rostopic echo /scan_navigation/shadow_cmd_vel
```

在 Foxglove 中查看目标和规划曲线。机器人静止时不会跟随轨迹，因此影子跟踪可能超时；此方案用于检查规划与速度计算。

## 方案二：实机运行

用户在现场手持遥控器可接管，确认机器人站稳、路线可通行后，手动执行启动、目标发布和停止操作。平地测试在终端①启动：

```bash
cd /home/unitree/yichenwang/SCAN-Planner
bash tools/start_go2_navigation.sh enable_motion:=true check_goal_height:=false
```

终端②按公共操作确认 `enable_motion=true`，选择目标并发布。`check_goal_height=false` 只让平地到达按 XY 误差判断，XYZ 规划与端点检查保持不变，目标 Z 仍需正确填写。

需要三维到达判定的楼梯/跨楼层实验，启动参数使用：

```bash
bash tools/start_go2_navigation.sh enable_motion:=true check_goal_height:=true
```

这是现有实验入口；楼梯自主执行仍待实机验证。跟踪器输出 `Move(vx, vy, vyaw)`，没有 Z 速度或足端落点控制。

结束本轮时，由用户在终端②执行：

```bash
rosservice call /scan_navigation/stop
```

也可使用遥控接管或启动终端①的 `Ctrl+C`，并确认机器人停稳。终端②中 `rostopic echo` 的 `Ctrl+C` 只停止显示。

当前为单目标入口，真机 guard 成功或失败退出会关闭整套 launch；下一轮重新启动。切换方案前结束自己启动的上一套节点，避免重复使用雷达/IMU。roslaunch 会启动或复用 11311 master，无需另开一份 roscore。

## Foxglove 与运行检查

Foxglove 桌面 App 使用 Foxglove WebSocket 连接 `ws://100.124.246.122:8765`，3D 显示参考系选择 `world`，启用：

- `/foxglove/cloud`：点云。
- `/scan_planner_node/goal_point`：机身目标。
- `/scan_planner_node/global_list`：参考路线。
- `/scan_planner_node/optimal_list`：优化轨迹。

定位延迟与话题频率：

```bash
rostopic delay -w 50 --tcpnodelay /LIO/odom_vehicle
# 在另一终端查看频率
rostopic hz /LIO/odom_vehicle
```

| 参数 | 当前值 |
| --- | --- |
| 速度上限：前后 / 横移 / 偏航 | 0.5 m/s / 0.4 m/s / 0.8 rad/s |
| 目标距离：XY / 三维 | 0.15–3 m / 不超过 3.5 m，相对当前起点 |
| 到达条件 | XY < 0.15 m，连续 0.4 s；开启高度判断时还要求 Z 误差 < 0.08 m |
| odom / cloud 数据年龄上限 | 1.0 s / 1.0 s；odom 超过 0.35 s 告警 |

报告位于 `SCAN-Planner/runtime/logs/scan_navigation_tracking.json`，含结束原因和末帧 XY/Z 误差；历史试验在 `runtime/logs/navigation_trials/`，ROS 日志在 `runtime/logs/ros/`。

## 源码与许可证

本包保留个人配置与控制适配，源码清单见 `SOURCE_MANIFEST.json`。原始数据、构建产物和共享驱动/SDK 不包含在仓库中。已有平地行走成功记录，78 项离线测试通过；新增平地高度判定选项和楼梯执行仍待真机验收。

SCAN 来自 [wuyi2121/SCAN-Planner](https://github.com/wuyi2121/SCAN-Planner)（Han Zheng、Zhe Chen、Yiwen Fu、Ming Yang、Tong Qin），遵循 [Apache-2.0](SCAN-Planner/LICENSE)。LIO 来自 [xiaofan4122/Elevator-LIO](https://github.com/xiaofan4122/Elevator-LIO)，保留 [GPL 许可证](elevator_lio_ws/src/Elevator-LIO/LICENSE)、[作者引用信息](elevator_lio_ws/src/Elevator-LIO/CITATION.cff) 和 [第三方声明](elevator_lio_ws/src/Elevator-LIO/include/ikd_tree/THIRD_PARTY_NOTICE.txt)。Go2 模型来自 [unitreerobotics/go2_urdf](https://github.com/unitreerobotics/go2_urdf)。
