# Go2-1 mode 3 单目标导航

上层向 `/scan_navigation/goal` 发布 `geometry_msgs/PoseStamped`，坐标系必须为当前 LIO 的 `world`，位置为踏面 XYZ，单位米。guard 从 LIO 读取机身起点，将踏面目标转换成期望机身高度（当前 `body_height=0.4 m`），自动生成起终两点的 `/initial_path`。SCAN 模式 3 接收地面参考路线并添加机身高度，发布三维 B-spline。用户不需要手工加高目标 Z。

`closed_loop_controller` 接收 guard 校验后的 `/scan_navigation/accepted_bspline`，结合 LIO 平面误差生成机体系前向、侧向和偏航速度。机身 Z 用于规划和三维到达监督，SDK 接口仍是 `Move(vx, vy, vyaw)`。有三维曲线不代表已验证沿途踏面支撑或实际上下楼能力。

日常入口 `bash tools/start_go2_navigation.sh` 默认 `enable_motion:=true`，启动时初始化 SDK。**用户发布有效目标即请求执行：实时输入及新轨迹检查通过后自动跟踪，没有二次确认或 30 秒预览确认期限。** `/scan_navigation/execute` 只保留兼容提示，返回 `success: false` 和“不需要确认”的说明，不启动、重启或排队任务。启动、目标发送、停止和接管均由用户本人操作。

## 影子实验

日常导航和手动调试共用 Go2-1 的 Noetic master `http://100.124.246.122:11311`。已有 roscore 时导航接入该会话，端口空闲时 roslaunch 会启动本机 master。默认启动组合包含禾赛、IMU、个人 LIO、SCAN 和 Foxglove。若要从手动实验切到完整导航，请先在自己启动这些节点的终端按 Ctrl+C，也请先结束占用同一硬件的仅规划实验。同一 master 上有待启动的同名节点时，脚本会列出冲突并退出。独立启动的 roscore 和查看话题的终端可以保留。

终端①由用户在 Go2 上启动。影子实验必须显式设置 `enable_motion:=false`，此时不连接 SDK，只输出候选速度：

```bash
cd /home/unitree/yichenwang/SCAN-Planner
bash tools/start_go2_navigation.sh enable_motion:=false
```

终端②新开 SSH 登录 Go2，选择 Noetic（菜单 `2`）。运行下面的命令确认 master 地址和运动开关，影子实验应分别显示 `http://100.124.246.122:11311` 和 `false`。

```bash
source /home/unitree/yichenwang/SCAN-Planner/tools/go2_mapping_env.bash
echo "$ROS_MASTER_URI"
rosparam get /go2_nav_guard/enable_motion
```

影子实验确认返回 `false` 后，从当前地图选取踏面目标，将 X/Y/Z 替换为实际数值并发布一次：

```bash
rostopic pub -1 /scan_navigation/goal geometry_msgs/PoseStamped "{header: {stamp: now, frame_id: world}, pose: {position: {x: X, y: Y, z: Z}, orientation: {w: 1.0}}}"
rostopic echo /scan_navigation/shadow_cmd_vel
```

Foxglove 显示参考系使用 `world`，提前开启 `/foxglove/cloud`、`/scan_planner_node/goal_point`、`/scan_planner_node/global_list` 和 `/scan_planner_node/optimal_list`。目标 Marker 表示期望机身位置，global_list 是初始引导，optimal_list 是局部优化曲线。生成可用轨迹后会显示：

```text
Automatic tracking started: body goal [...], traj ..., motion=False.
```

影子跟踪也自动开始，机器人静止时的候选速度与最终超时只能验证计算链路。动态跟踪效果需另用隔离回放或真实运动数据核对。若只想看轨迹而不跟踪，使用 README 中 master 11334 的 `start_go2_3d_planning.sh` 及其诊断工具。

## 真机操作与停止

新版 Python guard 无需编译，但正在运行的旧进程不会自动加载改动。用户先结束旧导航进程，再手动启动：

```bash
cd /home/unitree/yichenwang/SCAN-Planner
bash tools/start_go2_navigation.sh enable_motion:=true
```

**当前平地测试**可显式关闭到达判定中的高度条件，由用户在平整开阔处、持遥控器可接管时启动：

```bash
bash tools/start_go2_navigation.sh enable_motion:=true check_goal_height:=false
```

此选项仅将任务完成条件改为 XY 误差小于 0.15 m、连续满足 0.4 秒；进入范围后 guard 输出零速度等待稳定，Z 误差继续记录但不阻止平地到达。已经在 XY 到达范围内时，可以越过轨迹时间完成这 0.4 秒稳定判定；若 XY 再离开范围且轨迹已到期，仍会结束。定位时间、姿态、接管、心跳和运动范围检查均保留。XYZ 目标、踏面高度加机身高度、三维规划、碰撞检查及样条三维端点校验都不改变，因此仍应选择符合当前地图的目标 Z。`check_goal_height` 默认 `true`；楼梯或跨楼层必须保留 `true`，避免仅凭 XY 重合就误判已到达楼层。这是到达条件选项，SCAN 仍使用 navi_mode=3。

启动后可用 `rosparam get /go2_nav_guard/check_goal_height` 核对平地选项为 `false`。成功日志为 `goal reached in XY (height check disabled)`；默认三维成功日志仍为 `goal reached in XYZ`。跟踪报告的 `arrival_check` 和 `last_goal_error` 保存判定方式、退出时实测机身坐标、XY/Z 误差及连续满足时间，包括触发退出的最后一帧。平地选项目前通过离线逻辑验证，真实停止和到达效果待用户实测；停止与遥控接管方式见下文。

启动日志应含 `automatic execution after goal and trajectory checks`。终端②重新加载上述 11311 环境，核对 `enable_motion` 为 `true`。LIO 重启后从当前 `world` 点云重新选目标，不能直接沿用旧坐标。确认目标踏面、边缘余量与路线，并持遥控器准备接管后，再使用上述单次发布命令；**发送后可能直接走动，不再有预览等待阶段。** 真机启动按顺序显示 `Preparing SDK control with tracker disabled`、`SDK SwitchJoystick took ...`，完成控制权准备后重新提交参考路线，随后出现 `Automatic tracking started ... motion=True`。首次可用轨迹用于检查；准备控制权后，按最新位姿重建参考路线，并再次检查新局部轨迹起点与当前机身的距离。这个额外规划不需要用户再次发目标，也不改变 SCAN 模式3原有局部重规划算法。进入跟踪不代表机器人已经实际位移或完成目标。

用户可手动请求结束本轮：

```bash
rosservice call /scan_navigation/stop
```

遥控接管和启动终端 Ctrl+C 同样保留。代码在已接管 SDK 时请求零速度、StopMove 并恢复遥控；实际停止、控制权恢复和楼梯运动仍待现场验收，不能把退出程序等同已确认停稳。agent 不代为执行上述操作。

本入口仍为单目标试验：正在规划或跟踪时，同 frame/XYZ 的重复发布按重试处理，不重启任务；更换目标会结束本轮。收到 `Goal rejected` 后可重新提交目标；已结束的 guard 需要用户重新启动。真机 guard 为 required，结束会关闭本套 launch。影子 guard 结束时采集/规划可继续，用户确认旧实例结束后可手动运行 `rosrun scan_planner go2_nav_guard.py _enable_motion:=false`，再发新目标。

## 时间、轨迹与执行保护

取消的是人工确认及其倒计时，以下检查仍保留：

1. **接收目标**：接收回调检查 `world` 和接收时消息年龄 `[-0.1, 2.0]` 秒。`stamp: now` 在单次发布时赋值，不需要持续发布来维持目标。
2. **等待输入**：有效目标默认最多等待定位、点云及状态就绪 30 秒，使用单调时钟。此 `goal_wait_timeout` 与已删除的预览确认期限无关，可用 `goal_wait_timeout:=20.0` 等启动参数配置。等待期间不重复校验旧目标时间戳；输入恢复后自动开始规划。到期清除请求，之后恢复不会重放旧目标。
3. **规划与校验**：输入就绪后根据当前 LIO 起点发布参考路线，每次规划最多等待 10 秒。核对参考确认时间、轨迹时间与编号、曲线起点和当前机身距离、三维终点以及试验范围。影子模式通过后直接交付；真机模式先保持跟踪器关闭，调用 SDK 准备控制权并保持零速度，然后重新检查定位、点云、遥控和机器人反馈，从最新位姿重新规划，通过后才交付并启用跟踪。控制权准备期间收到停止请求、新目标或恢复后发现无效输入时，不会启用跟踪。取得控制权前，输入暂时过期可暂停处理，超时清除请求、保持等待；取得控制权后，输入失效或重规划超时会结束任务并请求停止/恢复遥控。后续重规划也经过轨迹校验。
4. **跟踪**：持续检查输入和控制器状态，定位失效、遥控输入、姿态超限、断流、卡滞或任务超时仍会中止本轮；不会自动恢复运动。

定位数据年龄是 `Go2 当前 ROS 时间 − 消息 header.stamp`，不是输出周期或 Mac 显示延迟。本轮测试将定位 `odom_max_age` 和 LIO 点云 `cloud_max_age` 的默认上限均设为 **1.0 秒**，定位告警门限仍为 `odom_warn_age=0.35` 秒。三者均可通过同名启动参数配置，必须有限，且 `0 < odom_warn_age <= odom_max_age`、`cloud_max_age > 0`。定位年龄超过 350 ms、但不超过 1 秒时只打印 `Localization latency warning`，其他检查通过时不暂停或中止；定位或点云年龄超过各自上限时，取得控制权前可暂停等待，取得控制权后中止任务。定位/点云回调到达间隔上限仍为 **0.4/0.7 秒**，所以真实断流可能在数据年龄达到 1 秒前触发停止。可用 `rostopic delay /LIO/odom_vehicle` 和 `rostopic delay /LIO/clouds_lidar` 只读观察。

Python 修改无需编译，但用户需手动重启导航进程加载。重启后，在同一 11311 环境分别运行 `rosparam get /go2_nav_guard/odom_max_age` 和 `rosparam get /go2_nav_guard/cloud_max_age`，默认均应返回 `1.0`；启动日志也分别打印定位及点云实际门限。可在启动时传 `odom_max_age:=0.5 cloud_max_age:=0.5` 恢复上一轮上限。1 秒是用户指定的试验设置，放宽不减少 LIO 处理延迟，跟踪器也没有定位延迟补偿；定位准确性、LIO 与 SDK 位移差异和楼梯执行效果仍待核对。上述定位时间门限与速度限幅是独立配置；目标自动执行策略保持不变。

单目标水平距离范围现为 **0.15–3 m**，按当前机身到目标的 XY 距离计算，不是要求 world X≤3。相关范围均可通过启动参数配置：`max_goal_xy=3.0`、`max_goal_distance=3.5`、`max_trial_displacement=3.7`，且须满足 `0.15 <= goal_xy <= goal_3d < trial_displacement`。三维距离按机身目标（踏面 Z 加 body_height）计算，并受实际规划前瞻约束；当前前瞻为 3.5 m。轨迹控制点距本轮 LIO 起点也须在 `max_goal_distance` 内。执行时 SDK 三维位移（影子模式使用 LIO）距跟踪起点不得超过 3.7 m；这是位移保护，非路径累计长度。

重启加载后在 11311 环境可用 `rosparam get /go2_nav_guard/max_goal_xy` 核对 `3.0`，启动日志及报告记录全部范围参数。3 m 目标还需有足够点云覆盖与可通行踏面；调整门限不扩大传感器视野，也不保证任何 3 m 目标都能生成或执行有效轨迹。

默认前后/侧向/转向限幅为 **0.5 m/s、0.4 m/s、0.8 rad/s**。`max_vx` 同时传给规划器的 `max_vel`、跟踪器和 guard；`max_vy`、`max_vyaw` 同时传给跟踪器和 guard。三者都是上限，不是恒定速度；跟踪器还将水平合速度限制为 `max(max_vx, max_vy)`，当前为 0.5 m/s。修改默认值后由用户手动重启导航加载，无需编译；显式传入同名启动参数会覆盖默认值。2026-11-12 按用户要求提高三轴限幅，侧向和转向值参考设备现有 `go2_control` 配置；尚未进行该配置下的硬件验收，也不代表此前 SDK 无运动响应及 LIO 位姿异常已解决。任务最长仍为 60 秒。默认到达判定为实测机身 XY 误差小于 0.15 m、Z 误差小于 0.08 m，连续满足 0.4 秒。roll/pitch 门限仍为 0.3 rad。跟踪器使能心跳断流 0.25 秒后停止输出有效跟踪，硬件效果须单独验收。

本机和[官方 Python SDK 的 `Move()`](https://github.com/unitreerobotics/unitree_sdk2_python/blob/master/unitree_sdk2py/go2/sport/sport_client.py)直接发送浮点速度，没有非零最低速度校验。SDK 允许发送小数值不代表底层能在该速度下稳定行走；当前设备的最低有效速度或低速死区尚未实测，不能把上述上限当作 SDK 的最低速度。

使能心跳由完成输入检查的 guard 主循环发送，没有独立无条件续发线程。设备现有 SDK 的 `SwitchJoystick` 等待回复，因此只在跟踪器关闭时准备控制权；`Move` 使用 `_CallNoReply`，不等待运动服务回复，但底层发送或调度仍可能阻塞。跟踪中若 guard 发出有效心跳的间隔超过 0.25 秒，会明确报 `guard heartbeat gap ... trajectory must be restarted` 并结束，不再恢复许可后继续沿用已被控制器作废的轨迹。这个门限与定位 1 秒、未到目标时连续零速度 1 秒的检查相互独立；本次没有放宽任何心跳/停止保护，也不解决 LIO 的计算延迟。

日志 `Goal received ... header check: valid` 仅表示目标收到且头部有效；`Goal processing paused` 给出等待输入的原因；`Automatic tracking started` 表示已交付有效曲线；`TRIAL ENDED` 给出任务结束原因。不要用旧的 Foxglove Marker 判断当前是否仍有任务。

拒绝详情为 `runtime/logs/scan_navigation_last_rejection.json`，结束报告为 `runtime/logs/scan_navigation_tracking.json` 及 `runtime/logs/navigation_trials/`。报告包括 `execution_policy=automatic_after_validation`、目标接收时间、输入年龄、`odom_max_age`/`cloud_max_age`/`odom_warn_age`、`range_limits`、拒绝原因、已接受曲线和跟踪采样；新增 `sdk_calls` 记录各调用的阶段、耗时及返回值/异常，`max_enable_gap_s` 记录跟踪心跳的最大间隔。超过 100 ms 的 Move 发送和控制权/停止调用会打印耗时。Mac/Go2 的离线测试只使用内存 ROS/SDK 替身，不构成硬件运动验收。
