# Go2-1 遥控定位诊断实验

目的：区分 IMU 传播异常、雷达去畸变/匹配异常与计算延迟。ROS1 Noetic，独立 master 11336。
用户本人遥控；本入口只含雷达、IMU、LIO 和 rosbag，没有规划器、运动控制器或 SDK 控制客户端。
只读解析检查不能代替首次现场采集验证；首次使用先检查原始话题录制连接及 LIO 输出，再开始遥控动作。

## 准备

- 选择开阔平地、可见墙角/立柱等固定结构的环境，避开楼梯和移动人群。
- 在地面标记 A、B，相距实测 1 m；留足周边空间，用户持遥控器并能随时停止。
- 用户确认之前自己的导航、控制桥、雷达和 LIO 终端均已退出，避免重复驱动或遗留控制输出。不要停止他人的进程。
- 先用遥控器让狗站稳，再启动采集；初始化阶段不走动。手机录像并口述动作阶段、实际距离，保留外部参照。
- 以下两个终端都先 `ssh go2-1`，进入机器人后执行；默认 zsh 可直接 source，无须另输入 bash。

## 终端①：先录原始数据

```sh
source /home/unitree/yichenwang/SCAN-Planner/tools/go2_mapping_env.bash
export ROS_MASTER_URI=http://127.0.0.1:11336 ROS_HOSTNAME=127.0.0.1
unset ROS_IP
mkdir -p /home/unitree/yichenwang/elevator_lio_ws/runtime/bags
roslaunch -p 11336 /home/unitree/yichenwang/SCAN-Planner/tools/go2_lio_diagnostic.launch stage:=sensors
```

roslaunch 自动启动本轮 roscore。看到 `Recording to ...bag` 后保持运行；不要马上走动。

## 终端②：核对录包，再启动 LIO

```sh
source /home/unitree/yichenwang/SCAN-Planner/tools/go2_mapping_env.bash
export ROS_MASTER_URI=http://127.0.0.1:11336 ROS_HOSTNAME=127.0.0.1
unset ROS_IP
rosnode info /lio_diagnostic_record
rostopic hz /lidar_points /go2/imu
```

检查 recorder 的 Subscriptions/Connections 已连接两个原始输入话题，频率约 10 / 500 Hz。
观察约 5 秒，按 Ctrl+C **只结束 hz 检查**，然后在终端②执行：

```sh
roslaunch -p 11336 /home/unitree/yichenwang/SCAN-Planner/tools/go2_lio_diagnostic.launch stage:=lio
```

这样录包先获得静止原始输入，再启动 LIO，便于之后从初始化状态离线重放。第二阶段复用相同传感器/算法配置和默认日志配置。
等待 LIO 初始化完成并开始发布新位姿；终端①应出现订阅 `/LIO/odom_imu` 和 `/LIO/odom_vehicle` 的记录。
若没有定位输出、录包报错或任一节点退出，先保持狗静止并排查，不进行后面的动作。

## 约三分钟的动作顺序

| 阶段 | 用户遥控动作 | 观察目的 |
| --- | --- | --- |
| 1 | 在 A 点保持静止 40 秒 | 初始化后漂移、加速度/角速度偏置 |
| 2 | 小幅原地转约 30°，停 10 秒；转回原朝向，停 10 秒 | 转动引起的时间/外参/去畸变问题 |
| 3 | 缓慢直行 A→B，共 1 m，约 10–20 秒；停 20 秒 | 估计距离、侧向漂移、运动后是否仍漂 |
| 4 | 用户按现场情况缓慢回 A，尽量恢复原朝向；静止 30 秒 | 返回误差与停止后的定位稳定性 |

不追求严格按秒完成，手机录像口述“静止/开始转/停/开始直行/到 B/回 A”即可。
只有用户操作遥控器。若出现异常动作，先用遥控器停止/接管并确认停稳；Ctrl+C 不是机器人停止命令。

## 收尾与结果检查

先让狗停稳。终端② Ctrl+C 结束 LIO，等待日志/PCD保存并返回提示符；随后终端① Ctrl+C 结束录包和传感器，等待正常退出。

终端①已加载环境，可执行：

```sh
ls -lh /home/unitree/yichenwang/elevator_lio_ws/runtime/bags/lio_diagnostic_*.bag*
```

确认本次文件为 `.bag`，没有仍在写入的 `.bag.active`。把上面显示的完整文件路径填入 `rosbag info 文件路径`，确认包含 `/lidar_points`、`/go2/imu`、`/LIO/odom_imu`、`/LIO/odom_vehicle`。
原始 bag 留在机器人；代码同步默认排除大体积录制，不需要先传 Mac。
LIO 诊断 CSV、活动配置快照在 `/home/unitree/yichenwang/elevator_lio_ws/src/Elevator-LIO/temp/<启动时间>/`；ROS 控制台日志在 SCAN-Planner 的 `runtime/logs/ros/`。

结束后提供 bag 文件名、A/B 实测距离、各阶段是否出现异常及视频即可。分析先做输入时间和 IMU 检查，再按同一帧时间对齐传播/融合状态、匹配残差和更新量。
默认配置保存后验轨迹。原始 IMU 可从 bag 提取。若需高频先验、逐样本 IMU 文件或发布耗时，应单独设计离线回放；本次原样保留基线日志配置。
