# Local Navigation · Go2 局部导航

本仓库负责把地面目标或途经点转换为机器人运动：定位与建图、局部轨迹规划、跟踪和运动保护。任务决策和导航评测由上层项目负责。两者通过目标和状态接口衔接，部署本仓库不需要克隆上层项目。

| 目录 | 用途 |
| --- | --- |
| [SCAN-Planner](SCAN-Planner/) | 规划、轨迹跟踪、导航保护、启动脚本与测试 |
| [elevator_lio_ws](elevator_lio_ws/) | Elevator-LIO 工作区，ROS 包为 `lio` |
| [go2_control](go2_control/) | 控制接口参考源码，当前导航不启动它 |
| [stairs-benchmark](stairs-benchmark/) | [Urban Stairs v1](stairs-benchmark/urban/) 的 32 个固定场景、资产校验与 Go2 直梯自检 |

### 获取代码与离线检查

```bash
git clone git@github.com:BieChenovo/Local-Navigation.git
cd Local-Navigation
(cd stairs-benchmark/urban && sha256sum -c SHA256SUMS)  # macOS 用 shasum -a 256 -c SHA256SUMS
(cd SCAN-Planner/tests && python3 -m unittest test_3d_goal test_go2_nav_guard test_goal_terminal test_guard_recovery)
```

离线检查不连接机器人。只查看楼梯时，直接用浏览器打开 `stairs-benchmark/urban/assets/index.html`。实机部署和 SCAN 楼梯评测属于不同环节，场景库不代表实机通过率。

## Go2-1 实机导航

**验证范围**　2026-12-19 的平地初版已在 Go2-1 完成单点导航和连续目标实测。本次 Guard 距离检查调整已通过离线测试，尚未实机验证。自主上下楼仍待验证，楼梯测试曾出现轨迹偏离楼梯方向的问题。

ROS1 Noetic 下的 SCAN-Planner Mode 3 连续导航。上层提交当前 `world` 坐标系中的单个地面目标或一组有序途经点。SCAN 滚动规划三维机身轨迹，跟踪器输出前进、横移和偏航速度。

```text
Hesai LiDAR + Go2 IMU → Elevator-LIO → 位姿与点云
目标或路径 → go2_nav_guard → /initial_path → SCAN-Planner
SCAN-Planner → /scan_navigation/plan → Guard 校验 → 闭环跟踪器
跟踪速度 → go2_nav_guard → Go2 SDK（实机）
跟踪速度 → /scan_navigation/shadow_cmd_vel（影子）
```

## 部署与编译

部署环境为 Ubuntu 20.04、ROS1 Noetic、Jetson Orin NX、Hesai XT16 和 Go2 机身 IMU。需要 catkin、Eigen3、PCL、OpenCV、Armadillo、yaml-cpp、TBB、Qt5、NumPy，以及 Noetic 的 pcl_ros、cv_bridge、RViz、robot_state_publisher、xacro、foxglove_bridge 等依赖。

将本目录的 `SCAN-Planner/` 和 `elevator_lio_ws/` 分别部署到下表位置，更新已有工作区时保留个人改动。**本版更新了 `scan_planner/GuardedPlan`，新增原始终点、占用回退标记与回退距离。更新后需重新编译 SCAN，并在新终端加载环境。**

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

在当前 `world` 点云中选地面坐标，单位为米。Guard 根据机身位姿补起点，SCAN 对地面点加 0.40 m 作为机身目标。平地上机身 Z 接近 0 时，地面 Z 通常接近 −0.40 m，具体以当次测量为准。LIO 重启后重新选点。

### 交互式输入

```bash
python3 ~/yichenwang/SCAN-Planner/tools/goal.py
```

每行提交一个任务。单点用 `X Y Z`，多点用 `X1 Y1 Z1; X2 Y2 Z2`。将字母替换为本次实测值，最后一点是终点。**实机模式按回车即提交，通过校验后自动运动。** 等输入提示再次出现再提交下一行。若只检查输入格式，可在命令末尾加 `--dry-run`，此时不连接 ROS。

`q` 或 `Ctrl+C` 只退出输入端，已提交的任务会继续。导航重启后重新打开输入端。

### ROS 话题接口

上层程序可直接发布下列消息。每次只用一个输入来源。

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

Guard 返回 `waiting` 表示可以接收新任务。到达和接管前的部分目标拒绝都会回到这个状态，结果以终端①和报告为准。执行中提交不同的有效目标会替换本次任务，Guard 先结束当前跟踪、释放控制权，再按最新位姿重规划。任务不排队，重复提交相同目标不会重新计时。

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

现场操作员确认机器人站稳、平地路线开阔且终点有缓冲空间，手持遥控器可随时接管。终端①按默认的三维到达条件启动。

```bash
cd /home/unitree/yichenwang/SCAN-Planner
bash tools/start_go2_navigation.sh enable_motion:=true check_goal_height:=true
```

终端②确认 `enable_motion=true` 后再提交任务。若平地实验只考察水平到达，可在启动时改用 `check_goal_height:=false`。Z 仍参与规划和轨迹检查。跟踪器向 SDK 提交 `Move(vx, vy, vyaw)`，没有独立的 Z 速度或足端落点控制。

异常时优先用遥控器接管并确认实际停稳。结束导航时，由用户在终端②执行停止命令。

```bash
rosservice call /scan_navigation/stop
```

终端①按 `Ctrl+C` 可结束整套启动程序。查看话题时按 `Ctrl+C` 只停止显示。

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
rostopic echo /scan_navigation/plan/goal_backtrack_m
rostopic delay -w 50 --tcpnodelay /LIO/odom_vehicle
rostopic hz /LIO/odom_vehicle
```

| 参数 | 默认值或行为 |
| --- | --- |
| 集成启动的速度上限 | 规划水平合速度 0.90 m/s，控制水平合速度 1.00 m/s，偏航 0.80 rad/s |
| 任务距离 | 无固定上限。相邻点之间（含起点）的水平间距至少 0.15 m |
| 局部规划视距 | 沿参考轨迹累计约 3.5 m 选点，遇到占用可前后调整。Guard 不按局部目标或样条控制点距机身的半径拒绝轨迹 |
| 全局终点被占用 | 允许沿参考轨迹回退至多 0.50 m，以生效终点判断到达。报告保留原目标和生效目标 |
| 位移保护 | 从跟踪起点计算，允许位移为 `max(3.7 m, 参考折线三维长度 + 1 m)` |
| 跟踪时限 | 首次进入 `tracking` 后整项任务共用 60 秒，滚动重规划不重置 |
| 到达条件 | 末段水平误差小于 0.30 m，默认还要求高度误差小于 0.30 m，持续 0.4 s |
| 轨迹校验 | 起点与机身的水平和高度偏差各小于 0.30 m。样条终点与规划目标的水平和高度偏差分别小于 0.15 m 和 0.08 m。端点校验不能证明整条曲线无碰撞或均在已观测区域内 |
| odom / cloud 数据年龄上限 | 1.0 s / 1.0 s，odom 超过 0.35 s 告警 |

`max_goal_xy`、`max_goal_distance`、`max_trial_displacement` 默认均为 `0.0`，表示关闭固定上限。可分别设定水平总长、三维总长和起点位移上限。

在 `SCAN-Planner/runtime/logs/` 下查看 `scan_navigation_tracking.json` 的结束原因和到达误差。接管前被拒绝并返回等待的任务记录在 `scan_navigation_last_rejection.json`，历次试验在 `navigation_trials/`，ROS 日志在 `ros/`。

## 源码与许可证

本包保留个人配置与控制适配，源码清单见 `SOURCE_MANIFEST.json`。原始数据、构建产物和共享驱动/SDK 不包含在仓库中。发布前在 Mac 通过 129 项 Python 离线测试、C++ 水平合速度测试及单点、多点输入检查。

SCAN 来自 [wuyi2121/SCAN-Planner](https://github.com/wuyi2121/SCAN-Planner)（Han Zheng、Zhe Chen、Yiwen Fu、Ming Yang、Tong Qin），遵循 [Apache-2.0](SCAN-Planner/LICENSE)。LIO 来自 [xiaofan4122/Elevator-LIO](https://github.com/xiaofan4122/Elevator-LIO)，保留 [GPL 许可证](elevator_lio_ws/src/Elevator-LIO/LICENSE)、[作者引用信息](elevator_lio_ws/src/Elevator-LIO/CITATION.cff) 和 [第三方声明](elevator_lio_ws/src/Elevator-LIO/include/ikd_tree/THIRD_PARTY_NOTICE.txt)。Go2 模型来自 [unitreerobotics/go2_urdf](https://github.com/unitreerobotics/go2_urdf)。
