# Go2-1 局部导航

ROS1 Noetic 下的 SCAN-Planner Mode 3 连续导航。上层提交当前 `world` 坐标系中的单个地面目标或一组有序途经点。SCAN 滚动规划三维机身轨迹，跟踪器输出前进、横移和偏航速度。

```text
Hesai LiDAR + Go2 IMU → Elevator-LIO → 位姿与点云
目标或路径 → go2_nav_guard → /initial_path → SCAN-Planner
SCAN-Planner → /scan_navigation/plan → Guard 校验 → 闭环跟踪器
跟踪速度 → go2_nav_guard → Go2 SDK（实机）
跟踪速度 → /scan_navigation/shadow_cmd_vel（影子）
```

| 目录 | 用途 |
| --- | --- |
| `SCAN-Planner/` | 规划、轨迹跟踪、nav_guard、启动脚本与测试 |
| `elevator_lio_ws/` | 个人 LIO 工作区，ROS 包为 `lio` |
| `go2_control/` | 控制接口参考源码，当前导航不启动它 |

## 部署与编译

部署环境为 Ubuntu 20.04、ROS1 Noetic、Jetson Orin NX、Hesai XT16 和 Go2 机身 IMU。需要 catkin、Eigen3、PCL、OpenCV、Armadillo、yaml-cpp、TBB、Qt5、NumPy，以及 Noetic 的 pcl_ros、cv_bridge、RViz、robot_state_publisher、xacro、foxglove_bridge 等依赖。

将本目录的 `SCAN-Planner/` 和 `elevator_lio_ws/` 分别部署到下表位置，更新已有工作区时保留个人改动。**本版新增 `scan_planner/GuardedPlan` 消息，升级后需重新编译 SCAN 并加载新环境。**

| 组件 | 路径 |
| --- | --- |
| SCAN | `/home/unitree/yichenwang/SCAN-Planner` |
| LIO | `/home/unitree/yichenwang/elevator_lio_ws` |
| Hesai 驱动（外部依赖） | `/home/unitree/drivers/hesai_ros1_ws` |
| Go2 IMU 驱动（实验室提供） | `/home/unitree/drivers/go2_imu_ros1_ws` |
| Unitree Python SDK（外部依赖） | `/home/unitree/unitree_sdk2_python`，包含可用的 CycloneDDS 依赖 |

驱动分别发布 `/lidar_points` 和 `/go2/imu`，SDK 使用网卡 `eth10`。日常 ROS master 为 `http://100.124.246.122:11311`。换设备时，须调整 `SCAN-Planner/tools/` 中环境与启动文件的路径、IP，以及 `go2_nav_guard.py` 的 SDK 路径和网卡。

在 Go2 的 Bash 终端编译并检查新消息。

```bash
source /opt/ros/noetic/setup.bash
source /home/unitree/drivers/hesai_ros1_ws/devel/setup.bash
source /home/unitree/drivers/go2_imu_ros1_ws/devel/setup.bash
cd /home/unitree/yichenwang/elevator_lio_ws
catkin_make -DCMAKE_BUILD_TYPE=Release -j2 -l2
source devel/setup.bash
cd /home/unitree/yichenwang/SCAN-Planner
catkin_make -DCMAKE_BUILD_TYPE=Release -DUSE_GPU=OFF -j2 -l2
source devel/setup.bash
rosmsg show scan_planner/GuardedPlan
```

LIO 生效配置为 `src/Elevator-LIO/yaml/root_config.yaml` → `sensors/xt16.yaml` + `runtime/mapping.yaml` + `logging/default.yaml`。当前近距过滤 `blind=0.3 m`，电梯模式关闭，ikd-tree 点云发布关闭。内部地图匹配仍工作。外参对应当前传感器安装。

## 终端②提交任务

两个终端均 SSH 登录 Go2。在终端①启动下方任一方案，再在终端②加载环境，确认模式和运动开关。

```bash
source /home/unitree/yichenwang/SCAN-Planner/tools/go2_mapping_env.bash
export ROS_MASTER_URI=http://100.124.246.122:11311
export ROS_IP=100.124.246.122
unset ROS_HOSTNAME
rosparam get /scan_planner_node/fsm/navi_mode
rosparam get /go2_nav_guard/enable_motion
rostopic echo -n 1 /scan_navigation/status
rostopic echo -n 1 /LIO/odom_vehicle/pose/pose
```

确认 `navi_mode=3`，初始状态为 `waiting`。**启动脚本默认 `enable_motion=true`，有效目标通过检查后自动执行，无需调用 `/scan_navigation/execute`。** 实机只由现场操作员发布任务，保持遥控器可接管。

目标取当前点云中的地面或踏面 XYZ，单位为米。Guard 用 LIO 机身位姿生成起点，SCAN 为地面参考点加上 0.4 m 机身高度。例如踏面 `z=-0.07` 对应机身目标 `z=0.33`。LIO 重启后需重新选点。以下两种输入任选一种，将占位符替换为实测数值。

**单个终点**用 `/scan_navigation/goal`。Guard 向 `/initial_path` 提交起点和终点，SCAN 在长段上自行插值。

```bash
rostopic pub -1 /scan_navigation/goal geometry_msgs/PoseStamped \
"{header: {stamp: now, frame_id: world}, pose: {position: {x: X, y: Y, z: Z}, orientation: {w: 1.0}}}"
```

**多点路径**用 `/scan_navigation/waypoints`。按顺序给出 1 至 64 个点，最后一点为终点，省略当前起点。下例包含一个途经点和一个终点。途经点用于引导曲线，系统只在最终目标判定到达。

```bash
rostopic pub -1 /scan_navigation/waypoints nav_msgs/Path \
"{header: {stamp: now, frame_id: world}, poses: [
  {pose: {position: {x: X1, y: Y1, z: Z1}, orientation: {w: 1.0}}},
  {pose: {position: {x: X2, y: Y2, z: Z2}, orientation: {w: 1.0}}}
]}"
```

成功到达并完成收尾后，Guard 回到 `waiting`，可继续提交新任务。执行中提交不同的有效目标会替换本次任务，Guard 先结束当前跟踪、释放控制权，再按最新位姿重规划。任务不排队，重复提交相同目标不会重新计时。

## 影子实验

终端①启动影子模式。

```bash
cd /home/unitree/yichenwang/SCAN-Planner
bash tools/start_go2_navigation.sh enable_motion:=false
```

该入口启动雷达、IMU、LIO、SCAN、跟踪器和 Foxglove，输出候选速度但不接通 SDK。终端②确认 `enable_motion=false`，发送目标，再查看速度。

```bash
rostopic echo /scan_navigation/shadow_cmd_vel
```

在 Foxglove 中查看目标和规划曲线。机器人静止时影子跟踪可能超时。此方案用于检查规划与速度计算。

## 实机运行

用户在现场手持遥控器可接管，确认机器人站稳、路线可通行后，手动执行启动、目标发布和停止操作。平地测试在终端①启动。

```bash
cd /home/unitree/yichenwang/SCAN-Planner
bash tools/start_go2_navigation.sh enable_motion:=true check_goal_height:=false
```

终端②确认 `enable_motion=true`，选择目标并发布。`check_goal_height=false` 只让平地到达按 XY 误差判断，XYZ 规划与端点检查保持不变，目标 Z 仍需正确填写。

楼梯或跨楼层实验需保留三维到达判定，启动时使用以下命令。

```bash
cd /home/unitree/yichenwang/SCAN-Planner
bash tools/start_go2_navigation.sh enable_motion:=true check_goal_height:=true
```

这是现有实验入口。楼梯自主执行仍待实机验证。跟踪器输出 `Move(vx, vy, vyaw)`，没有 Z 速度或足端落点控制。

结束导航时，由用户在终端②执行停止命令。

```bash
rosservice call /scan_navigation/stop
```

也可使用遥控接管或启动终端①的 `Ctrl+C`，并确认机器人停稳。终端②中 `rostopic echo` 的 `Ctrl+C` 只停止显示。

调用 `/scan_navigation/stop` 会结束导航进程。实机执行中发生遥控接管、跟踪超时、反馈失效或紧急停止时，Guard 会尝试停止并恢复遥控，退出后整套 launch 随之结束。请现场确认停稳和控制权。切换方案前结束自己启动的上一套节点，避免重复占用雷达和 IMU。roslaunch 会启动或复用 11311 master。

## Foxglove 与运行检查

Foxglove 桌面 App 使用 Foxglove WebSocket 连接 `ws://100.124.246.122:8765`，3D 显示参考系选择 `world`，启用以下话题。

- `/foxglove/cloud` 显示点云。
- `/scan_planner_node/goal_point` 显示机身目标。
- `/scan_planner_node/global_list` 显示参考路线。
- `/scan_planner_node/optimal_list` 显示优化轨迹。

在独立的 ROS 终端按需查看状态、滚动选点和定位延迟。每条命令持续输出，按 `Ctrl+C` 结束查看。

```bash
rostopic echo /scan_navigation/status
rostopic echo /scan_navigation/plan/local_target
rostopic echo /scan_navigation/plan/final_segment
rostopic delay -w 50 --tcpnodelay /LIO/odom_vehicle
rostopic hz /LIO/odom_vehicle
```

| 参数 | 默认值或行为 |
| --- | --- |
| 前后 / 横移 / 偏航速度上限 | 0.5 m/s / 0.4 m/s / 0.8 rad/s |
| 任务距离 | 无固定上限。相邻点之间（含起点）的水平间距至少 0.15 m |
| 局部规划视距 | 3.5 m，随位姿滚动更新 |
| 位移保护 | 从跟踪起点计算，允许位移为 `max(3.7 m, 参考折线三维长度 + 1 m)` |
| 跟踪时限 | 首次进入 `tracking` 后整项任务共用 60 秒，滚动重规划不重置 |
| 到达条件 | 末段 XY 误差小于 0.15 m，连续 0.4 s。默认还要求 Z 误差小于 0.08 m |
| odom / cloud 数据年龄上限 | 1.0 s / 1.0 s，odom 超过 0.35 s 告警 |

`max_goal_xy`、`max_goal_distance`、`max_trial_displacement` 默认均为 `0.0`，表示关闭固定上限。可分别设定水平总长、三维总长和起点位移上限。长任务仍受跟踪时限约束，按 0.5 m/s 直行 30 m 已需 60 秒。

报告位于 `SCAN-Planner/runtime/logs/scan_navigation_tracking.json`，含结束原因和末帧 XY/Z 误差。历史试验在 `runtime/logs/navigation_trials/`，ROS 日志在 `runtime/logs/ros/`。

## 源码与许可证

本包保留个人配置与控制适配，源码清单见 `SOURCE_MANIFEST.json`。原始数据、构建产物和共享驱动/SDK 不包含在仓库中。当前版本通过 96 项 Mac 离线测试。ROS 构建、连续导航、实机停止与接管、楼梯通行仍待机端验证。

SCAN 来自 [wuyi2121/SCAN-Planner](https://github.com/wuyi2121/SCAN-Planner)（Han Zheng、Zhe Chen、Yiwen Fu、Ming Yang、Tong Qin），遵循 [Apache-2.0](SCAN-Planner/LICENSE)。LIO 来自 [xiaofan4122/Elevator-LIO](https://github.com/xiaofan4122/Elevator-LIO)，保留 [GPL 许可证](elevator_lio_ws/src/Elevator-LIO/LICENSE)、[作者引用信息](elevator_lio_ws/src/Elevator-LIO/CITATION.cff) 和 [第三方声明](elevator_lio_ws/src/Elevator-LIO/include/ikd_tree/THIRD_PARTY_NOTICE.txt)。Go2 模型来自 [unitreerobotics/go2_urdf](https://github.com/unitreerobotics/go2_urdf)。
