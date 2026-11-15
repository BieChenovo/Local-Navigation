# Go2-1 工具索引

`tools/` 保留用户操作入口和共用代码；回归测试与测试配置集中在同级 `tests/`。运行日志写入 `runtime/`。下列命令均从 SCAN-Planner 项目根目录执行。

| 文件 | 用途 |
| --- | --- |
| `start_go2_navigation.sh` | 日常 mode 3 导航入口，与手动 Noetic 终端共用 master 11311。默认 `enable_motion:=true`，用户提交目标后通过输入及轨迹检查即自动执行，无二次确认 |
| `go2_navigation.launch` | 导航节点、跟踪使能门控、SDK 开关和速度上限配置 |
| `start_go2_3d_planning.sh` | 独立 master 11334 的真实传感器三维规划入口，不启动速度控制器或 SDK guard |
| `start_go2_mapping.sh` | 传感器、LIO 和地图显示入口；连接当前环境的 ROS master，不启动速度控制器 |
| `go2_lio_diagnostic.launch` | 遥控定位诊断：先 `stage:=sensors` 录原始输入，再 `stage:=lio` 启动 LIO；使用独立 master 11336，无运动节点，见 `docs/lio-diagnostic.md` |
| `go2_hesai_mapping.launch` | 共用配置；`start_inputs:=false` 复用已有雷达/IMU/LIO，`visualization:=false` 关闭模型与位姿显示，可单独追加 SCAN 排查延迟 |
| `go2_mapping_env.bash` | 用 source 加载个人 ROS1 环境，自动适配 Bash / zsh |
| `check_3d_goal.py` | 仅规划 master 11334 的单目标诊断工具；默认只检查，显式 `--publish` 才提交规划输入 |
| `scan_goal_geometry.py` | guard 和诊断工具共用的 XYZ、高度偏移、Path 和 B-spline 处理代码，运行时依赖 |
| `keypoint_recorder.py` | 原生 mode 2 的机身位姿记录工具 |
| `keypoint.yaml` | 原生 mode 2 读取的机身 world XYZ 序列；保留既有数据，重新建图后须核对坐标 |

导航步骤、现场条件、停止与接管方式见 [navigation.md](../docs/navigation.md)；建图说明见 [mapping.md](../docs/mapping.md)。影子导航显式使用 `enable_motion:=false`。真实楼梯运动、停止和接管效果仍待用户验收。

## 测试入口

| 文件 | 范围 |
| --- | --- |
| `tests/test_3d_goal.py` | 17 项纯离线几何与规划隔离检查，可在 Mac 执行 |
| `tests/test_go2_nav_guard.py` | 纯离线目标接收时间、几何、保护与启动配置检查，可在 Mac 执行 |
| `tests/test_guard_recovery.py` | 内存 ROS/SDK 替身验证完整 guard 主循环：有效目标自动执行、输入等待、超时不重放、轨迹校验、停止和执行阶段中止，不连接硬件 |
| `tests/test_mapping_inputs.py` | ROS master 11331 的合成点云映射回归，不启动硬件或运动控制器 |
| `tests/check_3d_planning.py` | ROS master 11333 的合成三维场景规划检查 |
| `tests/planner_only_3d.launch` | 合成三维场景使用的无控制器规划配置 |
| `tests/test_controller_enable.py` | ROS master 11337 的合成跟踪使能测试，候选速度只发到隔离测试话题 |
| `tests/smoke_go2_mapping.py` | ROS master 11332 的 60 秒真实传感器建图检查，会启动驱动和 LIO，需明确采集任务且无重复实例 |

纯离线检查：

```bash
python3 -B tests/test_3d_goal.py
python3 -B tests/test_go2_nav_guard.py
python3 -B tests/test_guard_recovery.py
```

其他测试需机器人上的 ROS1 Noetic 环境和已编译程序；目录整理后的硬件与 ROS 测试需另行复测。`check_mapping_world_cloud.launch` 已删除，映射回归直接调用原来的 `run.launch`，传入相同的无控制器配置。

## 原生 mode 2 记录工具

在已加载 ROS1 环境、连接正确 master 且现有 LIO 正常输出的终端执行：

```bash
python3 tools/keypoint_recorder.py
# 也可用 --odom /其他里程计话题 指定输入，默认 /LIO/odom_vehicle
```

回车、空格或 `a` 记录；`r` 替换；`d` 删除；`u` 撤销末点；`l` 列表；`s` 保存；`h` 或 `?` 显示帮助；`q` 保存退出。默认写入 `tools/keypoint.yaml`，会覆盖该配置，因此应先核对现有内容。

坐标是当前 LIO world 系的机身位置，单位米。mode 2 直接使用这些 XYZ，不再加机身高度；日常 mode 3 的 `/scan_navigation/goal` 使用踏面 XYZ，二者高度语义不同。
