# Local Navigation · Go2 局部导航

本仓库负责处理地面目标、途经点和原地相对转向：定位与建图、局部轨迹规划、跟踪和运动保护。任务决策和导航评测由上层项目负责。两者通过目标和状态接口衔接，部署本仓库不需要克隆上层项目。

| 目录 | 用途 |
| --- | --- |
| [SCAN-Planner](SCAN-Planner/) | 规划、轨迹跟踪、导航保护、启动脚本与测试 |
| [Stair-XYZ-Planner](Stair-XYZ-Planner/) | XYZ 联合优化与共享地形引导的 SCAN 对照，支持 L 型、U 型楼梯和 Isaac Lab 仿真 |
| [Stair-Height-Planner](Stair-Height-Planner/) | 独立的楼梯高度规划实验，固定 XY 和时间，优化 Z，支持 Isaac Lab 参考轨迹导出与位姿对比 |
| [elevator_lio_ws](elevator_lio_ws/) | Elevator-LIO 工作区，ROS 包为 `lio` |
| [go2_control](go2_control/) | 控制接口参考源码，当前导航不启动它 |
| [stairs-benchmark](stairs-benchmark/) | Urban Stairs v1：8 类、32 个楼梯场景，含图鉴、候选起点与资产校验 |

### 楼梯 XYZ 联合优化与 SCAN 对照

默认对 Urban Stairs 清单中的所有场景进行上下行对照。可加 `--scenes L02 U02` 只选两座楼梯。已配置 Isaac Lab 时从仓库根目录运行，安装位置按本机修改。结果写入新目录。

```bash
source stairs-benchmark/env.sh /data/go2-runtime
python Stair-XYZ-Planner/compare.py --simulate --out stairs-benchmark/runs/xyz-v1
```

无 GPU 时使用 `--prepare-only`。命令、配对评分、几何假设与 SCAN 基线定义见[实验说明](Stair-XYZ-Planner/README.md)。

### 固定 XY 的楼梯高度实验

原有 SCAN 的 ROS 启动和控制入口保持不变。Stair-Height-Planner 在仿真真值下计算机身高度参考，使用 Python 3.9+、C++14 和 Eigen 3。在仓库根目录可直接导出 S02 的上下行轨迹。

```bash
cd Stair-Height-Planner
python3 -B isaac.py export --scene S02 --direction both --out runtime/s02
```

输出包含各方向的 `plan.json` 与 `reference.csv`。支持的直梯、坐标约定、仿真位姿导入与离线对照见[新规划器说明](Stair-Height-Planner/README.md)。导出参考轨迹不会启动物理仿真。要在 Isaac Lab 中运行 SCAN 闭环跟踪，使用 [闭环跟踪指南](Stair-Height-Planner/README.md#闭环仿真)。ROS 与仿真共用同一个 C++ 跟踪函数。

### 获取代码与离线检查

```bash
git clone git@github.com:BieChenovo/Local-Navigation.git
cd Local-Navigation
(cd stairs-benchmark/urban && sha256sum -c SHA256SUMS)  # macOS 用 shasum -a 256 -c SHA256SUMS
(cd SCAN-Planner/tests && python3 -B -m unittest test_3d_goal test_go2_navigation_executor test_executor_recovery test_goal_terminal test_relative_turn)
```

离线检查不连接机器人。只查看楼梯时，直接用浏览器打开 `stairs-benchmark/urban/assets/index.html`。实机部署和 SCAN 楼梯评测属于不同环节，场景库不代表实机通过率。

## Go2-1 实机导航

**实验基线 `scan-go2-baseline-v1`**　2027-01-02 在 Go2-1 上编译并实测。平地连续两次 XYZ 任务均报告到达。位置由 Elevator-LIO 估计，未使用外部真值。自主上下楼尚未通过实机验收。

**已知限制**　原地转向 60° 和 180° 时，执行器分别累计约 54.6° 和 73.6° 后中止。LIO 估计的水平位移分别达到 10.2 cm 和 12.0 cm，超过 10 cm 保护阈值。两次均收到停车和恢复遥控回执。操作者未观察到明显平移，但定位在转向后继续漂移。出现此现象时应暂停导航，重新核实定位和场地坐标。

ROS1 Noetic 下的 SCAN-Planner Mode 3 连续导航。上层提交当前 `world` 坐标系中的单个地面目标或一组有序途经点。SCAN 滚动规划三维机身轨迹，跟踪器输出前进、横移和偏航速度。

```text
Hesai LiDAR + Go2 IMU → Elevator-LIO → 位姿与点云
目标或路径 → go2_navigation_executor → /initial_path → SCAN-Planner
SCAN-Planner → /scan_navigation/plan → 执行器校验 → 闭环跟踪器
跟踪速度 → go2_navigation_executor → Go2 SDK（实机）
跟踪速度 → /scan_navigation/shadow_cmd_vel（影子）
相对转角 → 扫掠检查 → SDK 航向闭环 → go2_navigation_executor → Go2 SDK（实机）
```

## 部署与编译

部署环境为 Ubuntu 20.04、ROS1 Noetic、Jetson Orin NX、Hesai XT16 和 Go2 机身 IMU。需要 catkin、Eigen3、PCL、OpenCV、Armadillo、yaml-cpp、TBB、Qt5、NumPy，以及 Noetic 的 actionlib、actionlib_msgs、pcl_ros、cv_bridge、RViz、robot_state_publisher、xacro、foxglove_bridge 等依赖。

将本目录的 `SCAN-Planner/` 和 `elevator_lio_ws/` 分别部署到下表位置，更新已有工作区时保留个人改动。**内部消息 `TurnClearance` 新增融合完成、开始检查和发布三个时间戳。更新后请重新编译整个 SCAN 工作区并重新加载环境。** 转向 Action 和 XYZ 接口保持不变。

| 组件 | 路径 |
| --- | --- |
| SCAN | `/home/unitree/yichenwang/SCAN-Planner` |
| LIO | `/home/unitree/yichenwang/elevator_lio_ws` |
| Hesai 驱动（外部依赖） | `/home/unitree/drivers/hesai_ros1_ws` |
| Go2 IMU 驱动（实验室提供） | `/home/unitree/drivers/go2_imu_ros1_ws` |
| Unitree Python SDK（外部依赖） | `/home/unitree/unitree_sdk2_python`，包含可用的 CycloneDDS 依赖 |

驱动分别发布 `/lidar_points` 和 `/go2/imu`，SDK 使用网卡 `eth10`。日常 ROS master 为 `http://100.124.246.122:11311`。换设备时，须调整 `SCAN-Planner/tools/` 中环境与启动文件的路径、IP，以及 `go2_navigation_executor.py` 的 SDK 路径和网卡。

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
rosmsg show scan_planner/TurnGoal
rosmsg show scan_planner/TurnClearance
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
rosparam get /go2_navigation_executor/enable_motion
rostopic echo -n 1 /scan_navigation/status
rostopic echo -n 1 /LIO/odom_vehicle/pose/pose
```

确认 `navi_mode=3`，初始状态为 `waiting`。**启动脚本默认 `enable_motion=true`，有效目标通过检查后自动执行，无需调用 `/scan_navigation/execute`。** 实机只由现场操作员发布任务，保持遥控器可接管。

在当前 `world` 点云中选地面坐标，单位为米。执行器根据机身位姿补起点，SCAN 对地面点加 0.40 m 作为机身目标。平地上机身 Z 接近 0 时，地面 Z 通常接近 −0.40 m，具体以当次测量为准。LIO 重启后重新选点。

### 交互式输入

```bash
python3 ~/yichenwang/SCAN-Planner/tools/goal.py
```

每行提交一个任务。单点用 `X Y Z`，多点用 `X1 Y1 Z1; X2 Y2 Z2`。将字母替换为本次实测值，最后一点是终点。**实机模式按回车即提交，通过校验后自动运动。** 等输入提示再次出现再提交下一行。若只检查输入格式，可在命令末尾加 `--dry-run`，此时不连接 ROS。

`q` 退出输入端。`Ctrl+C` 不会停止已经提交的 XYZ 任务。导航重启后重新打开输入端。位置目标的回显来自 `/scan_navigation/feedback`，包括滚动起点偏差、跟踪中止原因和最终到达结果。

### 原地相对转向

在同一输入端单独输入 `turn 90` 左转 90°，或 `turn -90` 右转 90°。支持大于 3°、不超过 360° 的转角绝对值。仅在平整开阔处由现场操作员提交，远离台阶和人，手持遥控器随时接管。等待转向结果时，`Ctrl+C` 会请求取消当前转向。异常时立即人工接管并确认停稳。

- 影子模式只预检扫掠空间，不连接 SDK。实机根据 SDK 航向增量闭环转向，误差进入 3° 后请求停止，角速度绝对值不超过 0.06 rad/s 且误差在容差内保持 0.30 s 才判定完成。
- Mode 3 每融合一帧有效的 LiDAR 点云，就用双圆柱模型按 1° 间隔检查 360 个朝向，完成后发布 `/scan_navigation/turn_clearance`。地图融合和 B 样条轨迹检查各自保留 20 Hz 定时器。没有新帧时不会定时重发转向图。
- 机身静止时，若转向图缺失或数据超龄且其他检查通过，执行器可在请求发出后的 2 秒内等新帧。接管后、首条转向指令前，最多再等 0.5 秒复查新反馈和转向图。等待期间可取消。
- 转动中每轮检查剩余转角。地图或定位数据超过 350 ms、碰撞、观测不足或地图越界都会中止任务。接管后中止会尝试停车并恢复遥控，不自动反向或续转。模型无法确认台阶支撑或机身以外的载荷安全。
- `goal.py` 显示最后一轮的 LIO 和图内数据年龄、接收频率及分段耗时。用「等待检查」查看融合完成至开始碰撞检查的间隔。试验日志中 `goal.turn_checks` 保留最近 1024 轮记录，单位为秒。
- 上层接口为 ROS1 Action [`/scan_navigation/turn`](SCAN-Planner/src/planner/plan_manage/action/Turn.action)。`angle_rad` 用弧度，`enable_motion` 须与执行器一致。预检通过返回 `preview_only=true`、`success=false`。实机核对 `success`、`release_confirmed` 和 `reason`。转向与导航互斥，等 `waiting` 再提交新任务。

### ROS 话题接口

上层程序可直接发布下列消息。每次只用一个输入来源。

**单个终点**用 `/scan_navigation/goal`。执行器向 `/initial_path` 提交起点和终点，SCAN 在长段上自行插值。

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

`waiting` 表示可以接收新任务。若最终轨迹到期仍未到达，执行器报告 `not_reached`。实机确认停车和恢复遥控后回到等待状态。执行 XYZ 任务期间，新的有效 XYZ 目标可替换原目标，执行器先释放控制权再重新规划。重复目标不会重启任务。

## 影子实验

终端①启动影子模式。

```bash
cd /home/unitree/yichenwang/SCAN-Planner
bash tools/start_go2_navigation.sh enable_motion:=false
```

该入口启动雷达、IMU、LIO、SCAN、跟踪器和 Foxglove，输出候选速度但不接通 SDK。终端②确认 `enable_motion=false`，发送 XYZ 目标后查看候选速度。相对转向的影子预检只返回空间检查结果。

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

调用 `/scan_navigation/stop` 会结束导航进程。实机跟踪出现持续偏离或无进展时，执行器结束当前目标，收到停车和恢复遥控的成功回执后回到 `waiting`，输入端显示 `[WARN]`。执行中出现定位跳变、越界、反馈失效或控制权归还未确认时，执行器可能退出并结束整套 launch。请现场确认停稳和控制权。切换方案前结束自己启动的上一套节点，避免重复占用雷达和 IMU。roslaunch 会启动或复用 11311 master。

## Foxglove 与运行检查

Foxglove 桌面 App 使用 Foxglove WebSocket 连接 `ws://100.124.246.122:8765`，3D 显示参考系选择 `world`，启用以下话题。

- `/foxglove/cloud` 显示点云。
- `/foxglove/occupancy` 和 `/foxglove/occupancy_inflate` 分别显示占据图与膨胀图。预览按需订阅，每秒刷新一次。Go2 的 `grid_map/display_cloud_hz=2.0` 只限制两张显示点云，无订阅时跳过生成。地图融合、碰撞检测与转向保护仍独立运行。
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
| 集成启动的速度上限 | 规划水平合速度 0.90 m/s，控制水平合速度 1.00 m/s，偏航 1.00 rad/s |
| 跟踪中的转向 | 航向误差绝对值超过 0.35 rad 时暂停平移，降至 0.26 rad 或以下恢复 |
| 任务距离 | 无固定上限。相邻点之间（含起点）的水平间距至少 0.15 m |
| 局部规划视距 | 沿参考轨迹累计约 3.5 m 选点，遇到占用可前后调整。执行器不按局部目标或样条控制点距机身的半径拒绝轨迹 |
| 全局终点被占用 | 允许沿参考轨迹回退至多 0.50 m，以生效终点判断到达。报告保留原目标和生效目标 |
| 位移与区域 | 默认不限制起点半径。`max_trial_displacement` 为正数时限制距跟踪起点的三维位移。`trial_bounds_xy` 默认关闭 |
| 跟踪时限 | 不限制整次任务时长，保留局部轨迹有效期、输入时效和控制器心跳检查 |
| 路径偏离 | 按 LIO 时间戳匹配已交付的局部轨迹。水平偏离超过 0.75 m 且持续至少 0.50 s 时结束目标 |
| 进度 | 实机前进累计 12 s 未取得 0.10 m 沿轨迹进展时结束目标。航向对准单独检查 12 s 内是否转过 0.05 rad，独立转向使用自身规则 |
| 定位跳变 | 相邻不同时间戳之间，位移上限为 `0.35 m + 2 × max_vxy × Δt`，偏航变化上限为 `0.35 rad + 2 × max_vyaw × Δt`。缓慢累积的漂移可能低于此阈值 |
| 到达条件 | 末段水平误差小于 0.30 m，默认还要求高度误差小于 0.30 m，持续 0.4 s |
| 轨迹校验 | 初始轨迹起点与机身的水平和高度偏差各小于 0.30 m。滚动重规划时起点超限只告警。样条终点与规划目标的水平和高度偏差分别小于 0.15 m 和 0.08 m。端点校验不能证明整条曲线无碰撞或均在已观测区域内 |
| XYZ 跟踪的 odom / cloud 数据年龄上限 | 1.0 s / 1.0 s，odom 超过 0.35 s 告警 |
| 相对转向 | 地图和定位最长 0.35 s，SDK 状态最长 0.15 s。SDK 或 LIO 各自相对转向起点的水平位移超过 0.10 m 即中止 |

`max_goal_xy`、`max_goal_distance`、`max_trial_displacement` 默认均为 `0.0`，表示关闭固定上限。可分别设定水平总长、三维总长和起点位移上限。

在 `SCAN-Planner/runtime/logs/` 下查看 `scan_navigation_tracking.json` 的结束原因和到达误差。接管前被拒绝并返回等待的任务记录在 `scan_navigation_last_rejection.json`，历次试验在 `navigation_trials/`，ROS 日志在 `ros/`。

## 独立诊断

日常导航仍使用 `SCAN-Planner/tools/`。静态规划的 `start_go2_3d_planning.sh` 和 `check_3d_goal.py` 已移至 [SCAN-Planner/tests](SCAN-Planner/tests/)，使用独立 master 11334。单目标诊断依赖 Go2-1 个人工作区的设备校验配置，仓库不包含个人配置文件。独立录包与 LIO 诊断配置 `go2_lio_diagnostic.launch` 也在该目录。使用真实传感器前应确认没有重复驱动实例。

## 源码与许可证

本包保留个人配置与控制适配，源码清单见 `SOURCE_MANIFEST.json`。原始数据、构建产物和共享驱动/SDK 不包含在仓库中。此基线通过 186 项 Python 离线测试和 C++ 水平速度、航向切换、转向空间测试。Go2-1 在隔离 ROS 环境中通过合成输入的地图更新与预览时延测试。

SCAN 来自 [wuyi2121/SCAN-Planner](https://github.com/wuyi2121/SCAN-Planner)（Han Zheng、Zhe Chen、Yiwen Fu、Ming Yang、Tong Qin），遵循 [Apache-2.0](SCAN-Planner/LICENSE)。LIO 来自 [xiaofan4122/Elevator-LIO](https://github.com/xiaofan4122/Elevator-LIO)，保留 [GPL 许可证](elevator_lio_ws/src/Elevator-LIO/LICENSE)、[作者引用信息](elevator_lio_ws/src/Elevator-LIO/CITATION.cff) 和 [第三方声明](elevator_lio_ws/src/Elevator-LIO/include/ikd_tree/THIRD_PARTY_NOTICE.txt)。Go2 模型来自 [unitreerobotics/go2_urdf](https://github.com/unitreerobotics/go2_urdf)。
