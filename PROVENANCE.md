# 来源与验证范围

## 发布来源

- 发布日期：2026-11-15。
- 导出源：Mac `go2-1-dev` 个人工作区中已同步的源码，不是重新下载上游默认分支。
- 本次 Go2-1 SSH 连接超时；未声称完成当日机器人文件复核、编译或硬件验证。
- SCAN 最近记录的 Git 基线为 `7582dfb42f8c29a60e4d87e5acf3d4f578aeffb6`，本包包含其后的个人工作树修改，不能仅用该 commit 重建本包。
- LIO 迁移记录的基线为 `1d79af77f3d9747ea57ef52a9b01d326a8ec561a`，来源为机器人 `/home/unitree/elevator_lio_ws`，迁入个人 `elevator_lio_ws` 后采用当前 XT16 配置及 `blind=0.3`。
- 逐文件导出内容以 `SOURCE_MANIFEST.json` 的 SHA-256 为准；本次整理不修改算法、控制逻辑或默认参数。
- 工作区生成的顶层 `src/CMakeLists.txt`、SDK 清单、历史 validation 报告、日志与数据不发布。包内 CMake、源码、配置、许可证、可视化资产和离线测试保留。

## 验证范围

既有记录：2026-11-12 一次约 1 m 平地试验得到 `goal reached in XYZ`。末保存 LIO 位姿相对机身目标的 XY/Z 误差约 6.44/6.97 cm；这是定位估计，不是外部真值。另一次平地试验已走近目标，但因约 9.26 cm 的 Z 误差超过原 8 cm 条件而退出。

之后增加 `check_goal_height=false` 的平地到达选项，默认仍为 `true`。新逻辑已通过离线回归，真实停止与到达效果待用户再测。楼梯自主执行未完成验收。

本次发布在导出后的目录执行纯离线几何、guard 和完整替身循环测试：17 + 16 + 45 = **78 项全部通过**。另核对 656 个导出文件的 SHA-256，以及 31 个 XML、20 个 Python 和 11 个 shell 文件的语法。没有启动传感器、ROS 节点、SDK 客户端或机器人运动，也没有在 Mac 冒充完成 Noetic/aarch64 编译。

仍需关注：定位漂移和 LIO/SDK 位移差异、运动时处理延迟、单目标退出行为、停滞检查中两路位移取最大值可能被定位漂移影响，以及清退阶段曾出现的 mutex 异常。当前版本是可继续验证的研究系统，不应描述为已完成多楼层部署。

## 许可证与归属

- SCAN-Planner 上游为 [wuyi2121/SCAN-Planner](https://github.com/wuyi2121/SCAN-Planner)，保留其 [Apache-2.0 LICENSE](SCAN-Planner/LICENSE)、作者信息及内部来源声明。本包含 Go2-1 传感器接入、导航 guard、跟踪与测试等个人适配。
- Elevator-LIO 保留其 [GPL-2.0 LICENSE](elevator_lio_ws/src/Elevator-LIO/LICENSE)、[作者与项目说明](elevator_lio_ws/src/Elevator-LIO/README.md)、`CITATION.cff` 和 [ikd-tree 第三方说明](elevator_lio_ws/src/Elevator-LIO/include/ikd_tree/THIRD_PARTY.md)。论文与作者信息以这些文件为准。
- `go2_control` 为工作区已有参考源码，其 manifest 中的声明按原样保留；本次不为它新增或推定额外许可。它依赖的共享 C++ SDK 快照不在包内。
- 外部 Unitree SDK、Hesai 驱动、ROS 和 Foxglove 各自遵循上游许可证。这里聚合多个组件，不将整个目录统一重新许可为某一个组件的许可证。
