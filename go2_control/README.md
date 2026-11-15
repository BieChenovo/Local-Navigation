# Go2 共享 ROS 控制驱动

计划共享目录：`/home/unitree/workspace/go2_control`，由 unitree 维护，其他账号可读和运行。
`/home/unitree/project/go2_control` 是机器上另一套既有部署，不能覆盖或混用。
源码由 Mac 的 go2-dev/src/go2_control 维护；旧的 yichenwang/workspace/go2_control 保留为原始副本。

## 构建与 SDK

支持 Ubuntu 20.04 / aarch64、ROS1 Noetic、ROS2 Foxy。使用机器现有 SDK2 源码的独立快照，
放在 third_party/unitree_sdk2。快照须保留 LICENSE、licenses 和第三方库，来源与哈希见 SDK_SNAPSHOT.json。
已有 SDK 没有 Git 元数据，因此不声明其上游 commit。

运行 `bash scripts/build_shared.sh`：将 SDK 安装到本项目 sdk/，再在独立干净环境编译两套 ROS。
只使用已有系统依赖，不执行 apt、不覆盖 /usr/local SDK、不运行 SDK 示例或控制节点。
每个任务必须从 go2-dev 的 robot_task.py begin 创建副本后构建。

依赖包括 cmake、g++、make、rsync、catkin_make、colcon，及两套 ROS 的 C++、geometry_msgs、std_srvs、
roslaunch/ros2launch、ROS2 rmw_fastrtps_cpp。SDK 官方构建说明：
https://github.com/unitreerobotics/unitree_sdk2

## 给使用者的入口

每次选一个版本，在新的 Bash 终端加载环境。加载环境不会启动机器人程序：

```bash
source /home/unitree/workspace/go2_control/env/ros1.bash
# 或另开终端：
source /home/unitree/workspace/go2_control/env/ros2.bash
```

只检查文件、动态库和包发现，不创建控制客户端：

```bash
bash /home/unitree/workspace/go2_control/scripts/check_shared.sh
```

以下命令会启动运动控制节点，只有现场条件确认、明确授权后才执行，两个版本不能同时控制机器人：

```bash
# ROS1 环境
roslaunch go2_contrl_ros1 cmdvel_relay.launch network_interface:=eth10
# 或 ROS2 环境
ros2 launch go2_contrl_ros2 cmdvel_relay.launch.py network_interface:=eth10
```

默认网卡 eth10 是本机当前机器人内网网卡。两套 SDK 均显式初始化 ChannelFactory。
ROS2 图通信使用已有 Fast DDS 中间件，以避免在同一进程混用 Foxy 和 SDK 的不同 CycloneDDS 库。
环境脚本清除当前 shell 的 CYCLONEDDS_URI，并优先加载项目内 SDK 动态库；不改任何账号的 .bashrc。
ROS_DOMAIN_ID、ROS_MASTER_URI 等由使用者按实际集成设置；换版本请开干净终端。

本次保留原有速度和超时参数（ROS1 launch 超时 2 秒，ROS2 为 0.5 秒）。
这是软件指令超时逻辑，不代表进程崩溃/退出后已确认机器人停止，也不能替代现场急停。
本次验证范围为编译与静态依赖；运动、看门狗效果和实际 DDS 通信仍需单独真机测试。

## 安装与目录归属

安装包准备好后，由 unitree 在终端运行包内 `bash scripts/install_shared.sh`。
它仅创建新的 `/home/unitree/workspace/go2_control`，复制 SDK 快照及源码并重新编译，已有目标目录会拒绝覆盖。
无需 sudo；不会安装/启动服务。若构建失败，保留目标目录和日志，修复后运行目标目录的 build_shared.sh。
其他用户只读共享安装；如要修改，请使用自己的副本。加载项目环境后编译别的项目可能受 SDK 搜索路径影响，请另开终端。

RealSense 源码位于 `/home/yichenwang/workspace/vendor/librealsense`；SDK 与 Viewer 已全局安装到 /usr/local，
供各账号使用。源码和 build-rsusb 是重建/排错记录，保持现状；删除构建目录需另行确认。
