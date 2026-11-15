# Go2 + external Hesai + body IMU: mapping test

## Start

On the robot's graphical desktop:

```bash
bash /home/unitree/yichenwang/SCAN-Planner/tools/start_go2_mapping.sh rviz:=true
```

Over SSH without a graphical display:

```bash
bash /home/unitree/yichenwang/SCAN-Planner/tools/start_go2_mapping.sh
```

Do not also start duplicate drivers/LIO. The launcher starts the Hesai driver, the read-only Go2 IMU driver, LIO, SCAN and visualization helpers. It does not launch a velocity controller. Ctrl+C stops the launched processes.

Keep the robot stationary during initialization (5–10 seconds). Then use the normal handheld controller to move slowly around a small area while observing the map. This moving test has not been performed remotely.

RViz fixed frame: world. Compare /LIO/clouds_lidar (current world-frame scan) against /grid_map/occupancy. Watch that fixed walls stay fixed when moving/turning. /grid_map/occupancy_inflate shows the collision buffer; /grid_map/sliding_map_bbox shows the moving local window. The occupancy display clips points above sensor height + 0.3m by the existing vis_height configuration; it is not a complete global reconstruction.

## 在正常独立 LIO 上逐步加入 SCAN

先保持已验证正常的 Hesai、IMU、个人 LIO 三个终端运行。下面的命令仅追加 SCAN 地图/规划主节点，用于对照集成负载下的定位延迟；运行效果待实测。所有终端共用 Noetic 和 11311，不运行完整导航入口或其他 SCAN 实例，不提交目标，机器人保持静止。

新开 SSH 终端并选择 Noetic（2）：

```bash
source /home/unitree/yichenwang/SCAN-Planner/tools/go2_mapping_env.bash
export ROS_MASTER_URI=http://100.124.246.122:11311
export ROS_IP=100.124.246.122
unset ROS_HOSTNAME
roslaunch /home/unitree/yichenwang/SCAN-Planner/tools/go2_hesai_mapping.launch start_inputs:=false visualization:=false foxglove:=false rviz:=false max_vel:=0.5
```

- `start_inputs:=false` 不启动雷达、IMU、LIO，订阅同一 master 上已有的 `/LIO/clouds_lidar`、`/LIO/odom_imu` 和 `/LIO/odom_vehicle`。
- `visualization:=false` 不启动机器人模型与位姿显示的三个辅助节点；Foxglove 和 RViz 分别由另外两个开关控制。
- 此入口没有 controller、guard 或 SDK；`max_vel:=0.5` 仅保持规划参数与导航一致。复现此前 0.15 m/s 的对照时，需在两种入口显式指定相同的旧上限。
- 本轮应只新增 `/scan_planner_node`。启动前后都检查 `rosnode list`，不能同时运行另一套 SCAN。

另一个相同 ROS 环境的终端，在追加 SCAN 前观察 30 秒基线，追加后继续观察 2 分钟：

```bash
rostopic delay -w 50 --tcpnodelay /LIO/odom_vehicle
```

记录加入 SCAN 前后延迟的趋势。若持续增长，在新加的 SCAN 终端 Ctrl+C，只退出该节点，保留独立驱动和 LIO，再观察是否恢复；不要在测量中途重启 LIO。完成这一对照后，再逐项加入显示与影子控制部分。导航入口的 `start_mapping:=false` 会连 SCAN 一起排除，不能替代这里的 `start_inputs:=false`。

## Mode 1 平地目标对照

个人机器人仓库的导入基线 `7582dfb42f8c29a60e4d87e5acf3d4f578aeffb6` 保存旧导航文件和历史备份。该基线的 `tools/REAL_NAVIGATION_TEST.md` 记录曾执行轨迹但超时，未验证成功到达，不能作为已通过的运动基线。旧入口还引用共享路径；不要直接恢复覆盖当前工作树。当前工程已保留 mode 1，可先复用现有版本做模式对照，不新建备份目录。

此对照只验证目标输入、规划与定位延迟，实际行走尚未验证。保持独立 Hesai、IMU、LIO 运行，由用户退出自己原来的 SCAN-only 终端。确认同一 master 无其他 SCAN、控制器、guard 或 SDK 运动入口，再在 Noetic 终端执行：

```bash
source /home/unitree/yichenwang/SCAN-Planner/tools/go2_mapping_env.bash
export ROS_MASTER_URI=http://100.124.246.122:11311
export ROS_IP=100.124.246.122
unset ROS_HOSTNAME
roslaunch /home/unitree/yichenwang/SCAN-Planner/tools/go2_hesai_mapping.launch start_inputs:=false navi_mode:=1 visualization:=false foxglove:=false rviz:=false max_vel:=0.5
```

机端 `--nodes` / `--dump-params` 解析通过，只有 `/scan_planner_node`，与同参数 mode 3 唯一参数差异为 `fsm/navi_mode`。真实 mode 1 运行结果待用户测试。首轮保持原功耗模式和显示负载；另一终端用 `rostopic delay -w 50 --tcpnodelay /LIO/odom_vehicle` 观察。退出该 SCAN 终端只停止本次规划节点，独立 LIO 保留。

提交平地规划目标前，先用 `rosparam get /scan_planner_node/fsm/navi_mode` 确认输出 `1`。mode 1 接收 `/move_base_simple/goal` 的 `geometry_msgs/PoseStamped`，X/Y 必须来自当前 LIO `world`。把下面 X/Y 替换为当前同一平面可通行目标的数字：

```bash
rostopic pub -1 /move_base_simple/goal geometry_msgs/PoseStamped "{header: {stamp: now, frame_id: world}, pose: {position: {x: X, y: Y, z: 0.0}, orientation: {w: 1.0}}}"
```

这里 `z: 0.0` 是接口占位值；源码先排除 z < -0.1 的请求，然后把目标高度设为本次 SCAN 启动收到的第一帧机身高度。它不是 mode 3 的踏面 Z，也不需要人工加 0.4m。mode 1 仍使用当前三维地图与优化器，并不是换成二维栅格规划器。无目标时两种模式的地图处理基本相同。

需要轨迹可视化时，由用户退出这个 SCAN 终端后，将同一命令的 `foxglove:=false` 改为 `true` 重开。Foxglove 使用 `world`，显示 `/foxglove/cloud`、`/scan_planner_node/goal_point`、`/scan_planner_node/global_list`、`/scan_planner_node/optimal_list`。这会增加显示节点负载，模式对照时两边须保持相同开关。

当前完整导航入口固定 mode 3，guard 会拒绝其他模式；不能通过 `rosparam set` 热切换，也不能直接把 mode 1 接到现有运动链。恢复旧运动代码或适配当前 guard 是另外的代码工作，运动由用户本人执行。

## Wiring and calibration

- Personal LIO package: /home/unitree/yichenwang/elevator_lio_ws/src/Elevator-LIO, from /home/unitree/elevator_lio_ws. Build in the personal workspace.
- LIO reads Hesai XT16 /lidar_points and the raw body IMU /go2/imu. Its root_config.yaml selects sensors/xt16.yaml, runtime/mapping.yaml and logging/default.yaml.
- SCAN consumes /LIO/odom_vehicle (body pose) and /LIO/clouds_lidar (world-frame scan). Keep its ray-origin extrinsics consistent with sensors/xt16.yaml.
- SCAN uses world-frame input points and calibrated IMU-to-LiDAR extrinsics for the ray origin. Do not use the generic Livox extrinsic defaults with this hardware.

## Changes

1. Real launch accepts cloud_is_world (default true for installed LIO).
2. LiDAR cloud and odometry use bounded approximate timestamp synchronization (20ms maximum).
3. Raycast generation uses uint32 tags and explicit wrap clearing instead of 8-bit generation reuse.
4. Configurable LiDAR extrinsic translation and rotation; map messages now carry publication timestamps.
5. GPU simulator backend disabled in CMake cache because bundled GLFW is x86, while this device is ARM64.

The original imported working tree, including its historical backups, is recoverable from the baseline Git commit.

## Validation

- catkin_make -DUSE_GPU=OFF -j2 -l2: passed. Existing OpenCV 4.2/4.5 link warnings remain; depth-camera execution was not tested.
- tests/test_mapping_inputs.py: world coordinates, stale timestamp rejection, matched input recovery, sustained >256 observations, no controller: passed on an isolated ROS master before the directory move; rerun in ROS to validate the updated entry path.
- tests/smoke_go2_mapping.py: 60-second live sensor→LIO→SCAN test passed before the directory move; no velocity controller. Results: validation/hardware-mapping.json. Log: runtime/logs/scan_real_mapping.log.
- Observed rates: LiDAR ~10 Hz, LIO ~10 Hz, occupancy publication ~17.6 Hz. Publication frequency is not the same as measurement fusion frequency.
- Observed position spans: 3.0mm / 1.4mm / 1.1mm. These are this test's position variation, not absolute accuracy or a moving-navigation guarantee.

Re-run the isolated hardware test:

```bash
bash -c 'source /home/unitree/yichenwang/SCAN-Planner/tools/go2_mapping_env.bash; python3 /home/unitree/yichenwang/SCAN-Planner/tests/smoke_go2_mapping.py'
```

It uses ROS master port 11332 and stops its own processes after the test. Do not run it concurrently with other copies of the sensor drivers.
