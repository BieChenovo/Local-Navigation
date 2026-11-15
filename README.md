# Go2-1 局部导航系统

这里保存 yichenwang 在 Go2-EDU_1 上使用的局部导航源码：**Hesai 点云与 Go2 IMU → Elevator-LIO → SCAN-Planner mode 3 → 闭环跟踪 → Go2 SDK**。上层输入当前 `world` 坐标系中的一个踏面/地面 XYZ 点，系统生成三维参考路线与局部轨迹，并输出机体系前后、横移和偏航速度。

本目录是现有个人工作区的源码发布，保留当前运行配置。**日常启动脚本默认 `enable_motion:=true`；有效目标通过检查后自动执行，没有二次确认。** 初次检查请显式使用 `enable_motion:=false`。本文的启动、发目标、停止和接管均由现场用户手动执行，agent 不代为操作机器人。

截至本次发布，已有平地短距离行走成功记录；楼梯自主执行、定位精度与停止/接管效果尚未完成系统验收。新增平地到达选项通过离线测试，仍需真机复测。三维规划能力不等于已完成足端规划或上下楼能力验收。

## 目录与源码范围

| 目录 | 内容 |
| --- | --- |
| [`SCAN-Planner/`](SCAN-Planner/) | SCAN 规划器、闭环控制器、`go2_nav_guard`、启动配置、Foxglove 显示、模型、测试与诊断工具 |
| [`elevator_lio_ws/`](elevator_lio_ws/) | 当前唯一使用的个人 LIO 工作区；包在 `src/Elevator-LIO`，ROS 包名为 `lio` |
| [`go2_control/`](go2_control/) | 既有 ROS1/ROS2 `cmd_vel` 转 SDK 源码参考；**当前导航不启动它** |
| [`SOURCE_MANIFEST.json`](SOURCE_MANIFEST.json) | 从 Mac 导出的逐文件 SHA-256，用于核对发布快照 |
| [`PROVENANCE.md`](PROVENANCE.md) | 基线、许可证、已验证范围与未完成事项 |

发布内容不包含 build/devel、虚拟环境、日志、bag、实测点云、认证信息和共享 SDK 二进制。Hesai 驱动、实验室 Go2 IMU 驱动和 Unitree Python SDK 是外部依赖，需在机器人上已安装；这不是可直接运行的系统镜像。保留的上游/历史 README 涉及其他平台或旧目录，**本机部署以本文为入口**。`go2_control` 的历史共享安装脚本不是本系统的安装步骤，其 SDK 快照未打包，不要与 guard 同时启动。

## 架构与上层接口

```mermaid
flowchart TD
  L[Hesai XT16: /lidar_points] --> O[Elevator-LIO]
  I[Go2 IMU: /go2/imu] --> O
  O -->|/LIO/odom_vehicle 与 /LIO/clouds_lidar| P[SCAN-Planner mode 3]
  G[上层: /scan_navigation/goal 踏面 XYZ] --> N[go2_nav_guard]
  O --> N
  N -->|/initial_path 地面参考路线| P
  P -->|/planning/bspline 三维机身轨迹| N
  N -->|/scan_navigation/accepted_bspline 与使能心跳| C[closed_loop_controller]
  O --> C
  C -->|机体系 vx vy yaw_rate| N
  N -->|enable_motion=true| S[SportClient.Move]
  C -->|enable_motion=false| D[/scan_navigation/shadow_cmd_vel]
```

| 接口 | 类型/语义 |
| --- | --- |
| `/scan_navigation/goal` | `geometry_msgs/PoseStamped`；`frame_id: world`，当前时间戳，位置为踏面 XYZ，单位米 |
| `/LIO/odom_vehicle` | `nav_msgs/Odometry`；当前机身位置与姿态，不是地面高度 |
| `/initial_path` | `nav_msgs/Path`；guard 根据当前机身起点与用户目标生成地面参考路线，供 SCAN mode 3 使用 |
| `/planning/bspline` | `scan_planner/Bspline`；SCAN 输出的候选三维机身轨迹 |
| `/scan_navigation/accepted_bspline` | guard 校验后交给跟踪器的轨迹 |
| `/scan_navigation/cmd_vel` | 真机模式下跟踪器的 `geometry_msgs/Twist`，由 guard 转交 SDK |
| `/scan_navigation/shadow_cmd_vel` | 影子模式下的候选速度，不接通 SDK |
| `/scan_navigation/stop` | `std_srvs/Trigger`；用户手动请求结束本轮 |

参考路线只提供起终点引导，SCAN 负责局部三维轨迹优化。当前适配层不负责全局寻路、楼梯入口搜索或足端落点规划。跟踪器使用三维样条的 XY 与航向计算速度，SDK 输出为 `Move(vx, vy, vyaw)`，没有直接的 Z 速度控制；沿坡面/台阶改变高度依赖机器人底层运动能力与实际可通行性。

这是**单目标试验入口**：真机 guard 成功或失败退出时，`required` 会关闭本套 launch。上层暂时不能把它当作可持续接收任意多目标的导航服务，也没有新增 ROS action 协议。`/scan_navigation/execute` 仅保留兼容提示，不再用于确认执行。

## 部署环境与路径

当前配置面向 Ubuntu 20.04、ROS1 Noetic、Jetson Orin NX 16GB、Hesai PandarXT-16 与 Go2 机身 IMU。LIO 源码也支持 ROS2，但本套 SCAN 集成使用 ROS1；不要混合 source ROS1/ROS2 环境。

这些路径是当前启动文件实际使用的值：

| 项目 | 路径/配置 |
| --- | --- |
| 个人 SCAN | `/home/unitree/yichenwang/SCAN-Planner` |
| 个人 LIO | `/home/unitree/yichenwang/elevator_lio_ws` |
| Hesai 驱动 | `/home/unitree/drivers/hesai_ros1_ws`，包 `hesai_ros_driver`，节点 `hesai_ros_driver_node` |
| IMU 驱动 | `/home/unitree/drivers/go2_imu_ros1_ws`，包 `go2_imu_driver`，节点 `go2_imu_driver_cpp` |
| Python SDK | `/home/unitree/unitree_sdk2_python`，须在运行 Python 中能加载其 CycloneDDS 等依赖 |
| SDK 内网接口 | `eth10`，在 `go2_nav_guard.py` 中配置 |
| 日常 ROS master | `http://100.124.246.122:11311` |
| Foxglove bridge | `ws://100.124.246.122:8765` |

Hesai 配置来自 `hesai_ros1_ws/src/HesaiLidar_ROS_2.0/config/config.yaml`；IMU 配置来自 `go2_imu_ros1_ws/src/go2_imu_driver/config/imu.yaml`。它们应分别提供 `/lidar_points` 与 `/go2/imu`。共享驱动源码/配置不在此发布包内，新设备必须先配置与验证这些依赖。Unitree SDK 上游见 [unitree_sdk2_python](https://github.com/unitreerobotics/unitree_sdk2_python)，Hesai 驱动上游见 [HesaiLidar_ROS_2.0](https://github.com/HesaiTechnology/HesaiLidar_ROS_2.0)。实验室 IMU 驱动需使用设备维护者提供的版本，不能仅靠安装一个同名 ROS 包替代。

脚本保留了已测试设备的绝对路径与 Tailscale 地址；**不能仅在本仓库的嵌套目录中编译后直接启动**。部署时应将两个项目放到上表位置。以下是新部署的复制方式，目标目录已有代码时会拒绝覆盖，避免覆盖双向同步中的改动：

```bash
# 在 Go2 上；PUB_ROOT 替换为本仓库 checkout 的实际位置
PUB_ROOT=/path/to/Agentic-Navigation-system/local_navigation
PERSONAL_ROOT=/home/unitree/yichenwang
mkdir -p "$PERSONAL_ROOT"
for project in SCAN-Planner elevator_lio_ws; do
  if [ -e "$PERSONAL_ROOT/$project" ]; then
    printf '已有项目，请先核对本地改动: %s\n' "$PERSONAL_ROOT/$project"
  else
    cp -a "$PUB_ROOT/$project" "$PERSONAL_ROOT/"
  fi
done
```

当前 Go2-1 的这两个个人目录已经存在，**无需为了此次发布重新复制或覆盖**。在其他设备上移植时，须审核 `tools/go2_mapping_env.bash`、`tools/start_go2_navigation.sh`、`tools/go2_navigation.launch`、`tools/go2_hesai_mapping.launch` 和 `src/planner/plan_manage/scripts/go2_nav_guard.py` 的路径、IP、网卡及硬件配置；不能假定只改环境变量就能覆盖所有值。

## 编译

构建与运行都在 Go2 的 Ubuntu/Noetic 环境完成，Mac 仅同步源码和运行离线测试。需要 catkin、编译工具、Eigen3、PCL、OpenCV、Armadillo、yaml-cpp、TBB、Qt5、Python3 NumPy，以及 ROS 的 roscpp/rospy、tf/tf2_ros、pcl_ros、cv_bridge、nodelet、RViz、robot_state_publisher、xacro、foxglove_bridge 等依赖。依赖安装由设备维护者处理；本说明不修改共享 SDK 或系统服务。

在一个干净的 Bash 终端中编译；此处 `bash` 是为 `setup.bash` 选择匹配的 shell，不是另一次 SSH 登录：

```bash
bash
source /opt/ros/noetic/setup.bash
source /home/unitree/drivers/hesai_ros1_ws/devel/setup.bash
source /home/unitree/drivers/go2_imu_ros1_ws/devel/setup.bash

cd /home/unitree/yichenwang/elevator_lio_ws
catkin_make -DCMAKE_BUILD_TYPE=Release -j2 -l2
source devel/setup.bash

cd /home/unitree/yichenwang/SCAN-Planner
catkin_make -DCMAKE_BUILD_TYPE=Release -j2 -l2
source devel/setup.bash
```

`src/CMakeLists.txt` 是 catkin 的工作区顶层文件，本包不保存该生成文件，由 `catkin_make` 建立。包内真正的 `CMakeLists.txt` 全部保留。不需要编译/启动参考目录 `go2_control` 来运行 guard 链路。修改 Python/launch/YAML 后需用户重启进程加载，修改 C++ 后需重新编译。

## 先做影子实验

终端①登录 Go2 后执行；会启动雷达、IMU、个人 LIO、SCAN、跟踪器与 Foxglove，但显式禁用 SDK 运动链路：

```bash
cd /home/unitree/yichenwang/SCAN-Planner
bash tools/start_go2_navigation.sh enable_motion:=false
```

已有 master 时复用，端口空闲时 roslaunch 启动 master，无需再开一份 roscore。先结束自己此前启动的同套驱动/LIO/规划进程，避免硬件重复占用；脚本会拒绝同一 master 上的同名节点。不要停止其他人的进程。`start_mapping:=false` 会同时排除传感器、LIO **和 SCAN**，不是单独关闭 LIO 的开关。

终端②也 SSH 到 Go2。环境脚本兼容 Bash/zsh，用 `source` 将变量加载到当前终端：

```bash
source /home/unitree/yichenwang/SCAN-Planner/tools/go2_mapping_env.bash
export ROS_MASTER_URI=http://100.124.246.122:11311
export ROS_IP=100.124.246.122
unset ROS_HOSTNAME
rosparam get /scan_planner_node/fsm/navi_mode
rosparam get /go2_nav_guard/enable_motion
rostopic echo -n 1 /LIO/odom_vehicle/pose/pose
```

前两项应为 `3` 和 `false`。定位延迟可用 `rostopic delay -w 50 --tcpnodelay /LIO/odom_vehicle` 查看，`Ctrl+C` 仅结束该监测。Foxglove 桌面 App 选择 Foxglove WebSocket，连接上表地址，3D 显示参考系选 `world`，开启 `/foxglove/cloud`、`/scan_planner_node/goal_point`、`/scan_planner_node/global_list` 和 `/scan_planner_node/optimal_list`。

从当前点云读取踏面 XYZ，将下面的 `X/Y/Z` **替换成实际数字**再执行一次；该命令用于当前影子会话，真机会话下同一命令会请求运动：

```bash
rostopic pub -1 /scan_navigation/goal geometry_msgs/PoseStamped "{header: {stamp: now, frame_id: world}, pose: {position: {x: X, y: Y, z: Z}, orientation: {w: 1.0}}}"
rostopic echo /scan_navigation/shadow_cmd_vel
```

影子速度可检查计算是否正常，但静止机器人不会跟随轨迹，最终超时不能用来判断闭环行走性能。若仅看轨迹而不做跟踪，可用独立规划入口 `tools/start_go2_3d_planning.sh`；其 master 为 11334，与日常 11311 不同，详见 [工具索引](SCAN-Planner/tools/README.md)。

## XYZ 怎么填写

`world` 的 1 个单位是 **1 米**。LIO 每次重新启动会建立新的坐标基准；初始机身位置接近 `(0,0,0)` 不表示地面 Z 为 0。不要沿用上次启动的坐标。

`/scan_navigation/goal` 的 Z 是地面/踏面高度。当前 `body_height=0.4 m`，转换后的机身目标为 `(x, y, z + 0.4)`。例如踏面 Z 为 `-0.07`，期望机身 Z 就是 `0.33`；这不是高度读错。只有当当前平地实际位于 `world Z≈-0.4` 时，填 `-0.4` 才对应机身 Z≈0。用当前点云和 `/LIO/odom_vehicle` 核对，不要把这个例子当通用固定目标。

当前默认局部目标的 XY 距离范围为 0.15–3 m、机身三维距离不超过 3.5 m，均相对于当前起点计算。必须有地图覆盖和可行路线，不表示任意 3 m 内的点都能执行。`orientation.w=1.0` 是有效单位四元数；当前接口主要使用位置 XYZ，跟踪航向由轨迹决定，不提供独立最终朝向任务。

## 用户手动进行平地真机测试

前提是影子检查完成、机器人站稳且遥控可正常行走，前方平整开阔，用户持遥控器能随时接管。结束影子启动终端后，由用户在终端①执行：

```bash
cd /home/unitree/yichenwang/SCAN-Planner
bash tools/start_go2_navigation.sh enable_motion:=true check_goal_height:=false
```

在终端②重新检查 `enable_motion=true` 与 `check_goal_height=false`，核对当前位姿/踏面，再手动发布前面的 XYZ 命令。目标检查、控制权准备和重新规划通过后即自动跟踪。默认速度**上限**为前后 0.5 m/s、横移 0.4 m/s、偏航 0.8 rad/s，不是恒定输出。

`check_goal_height:=false` 只把平地任务的成功条件改成 XY 误差小于 0.15 m、持续 0.4 s；Z 仍记录，XYZ 规划和端点检查不变，因此仍需正确填写目标高度。默认 `true` 还要求 Z 误差小于 0.08 m。楼梯/跨楼层应保留 `true`，不能因 XY 重合就判定到达另一层。平地新选项、实际到达与停止效果仍需用户验收，本文不把它视为已完成的楼梯方案。

需要结束时由用户执行：

```bash
rosservice call /scan_navigation/stop
```

也保留现场遥控接管和启动终端 `Ctrl+C`。代码在已取得 SDK 控制权时请求零速度、StopMove 和恢复遥控；现场应确认真实停稳，不能仅凭服务返回成功认定完成。`rostopic echo` 终端的 `Ctrl+C` 只停止显示，不是机器人停止命令。

## 定位配置、诊断与记录

唯一生效的个人定位配置链为：

```text
elevator_lio_ws/src/Elevator-LIO/yaml/root_config.yaml
  ├── sensors/xt16.yaml        # 话题、传感器类型与安装外参
  ├── runtime/mapping.yaml     # 过滤、融合、地图与电梯开关
  └── logging/default.yaml
```

当前 `blind=0.3 m` 是以 LiDAR 原点为中心的近距离点过滤，用于排除拓展平台自身回波，也会过滤该范围内真实障碍。`elevator.enable=false`；`ikdtree_pub_enable=false` 只关闭地图显示发布，**不表示关闭 LIO 内部 ikd-tree 匹配与建图**。外参属于这台机器人当前安装，换传感器位置后必须重新核对。不要加载历史 `Elevator-LIO/src/Elebator-LIO` 工作区。

可用以下只读检查确认加载版本：

```bash
rospack find lio
rospack find scan_planner
ps -eo pid,args | grep '[d]evel/lib/lio/lio'
```

应指向个人目录，实际进程应为 `/home/unitree/yichenwang/elevator_lio_ws/devel/lib/lio/lio`。采集时间年龄是“Go2 当前 ROS 时间减消息 `header.stamp`”，不是 Mac 显示耗时。当前 odom/cloud 年龄上限均为 1 s，odom 告警 0.35 s；回调断流上限分别为 0.4/0.7 s，跟踪使能心跳门限 0.25 s。超过限制可能结束任务，放宽门限不会减少计算延迟。

原实验中启用更多 Jetson CPU 核心改善了 LIO+SCAN 延迟，但不是定位精度或实时性的保证。排查时对比单独 LIO、加入 SCAN、完整导航，用 `top -H -d 1` 查看线程占用并同时观察 odom 延迟；不要只凭 Foxglove 刷新或 SDK 返回值判断机器人是否移动。

SCAN 运行报告位于 `SCAN-Planner/runtime/logs/scan_navigation_tracking.json`、`scan_navigation_last_rejection.json`、`navigation_trials/`；ROS 日志位于 `runtime/logs/ros/`。记录包含目标、退出原因、输入年龄、轨迹与采样、SDK 调用、`arrival_check` 和最后位姿误差。LIO 日志按其配置落在自身运行目录。这些运行产物各机独立保存，不随 Git 发布。

## 离线检查

无需 ROS/SDK/硬件，在 Mac 或 Linux 执行：

```bash
cd local_navigation/SCAN-Planner
python3 -B tests/test_3d_goal.py
python3 -B tests/test_go2_nav_guard.py
python3 -B tests/test_guard_recovery.py
```

第三项使用内存 ROS/SDK 替身，不连接机器人。其他 `smoke`、ROS 或采集测试不能视为同类离线测试；请先读 [工具索引](SCAN-Planner/tools/README.md)。本次发布检查与已完成的真机结果见 [PROVENANCE.md](PROVENANCE.md)。
