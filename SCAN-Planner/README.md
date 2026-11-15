# Go2-1 · SCAN-Planner

个人规划工程位于 `/home/unitree/yichenwang/SCAN-Planner`，使用同级 `elevator_lio_ws/` 内编译的定位节点。共享设备规则与个人项目规则见 `../AGENTS.md`。

| 目录 | 内容 |
| --- | --- |
| src/、tools/ | 规划源码、启动入口和共用工具 |
| tests/ | 离线回归、隔离 ROS 测试和硬件检查脚本 |
| docs/ | [建图说明](docs/mapping.md)和[个人 mode 3 导航说明](docs/navigation.md) |
| validation/ | 当前验证结果和原始导入依据 |
| runtime/ | 项目日志和 ROS 运行文件 |
| build/、devel/ | 当前路径生成的 catkin 产物 |

**楼梯三维规划入口**为 `bash tools/start_go2_3d_planning.sh`。它使用真实传感器、独立 master `http://127.0.0.1:11334` 和 `navi_mode=3`。在该 master 向 `/initial_path` 发布 world 系的地面参考路线，SCAN 加上 0.4 m 机身高度，结果发布到 `/planning/bspline`。该入口只做规划。

合成场景验证在机器人 ROS 环境中使用 `source tools/go2_mapping_env.bash` 和 `python3 tests/check_3d_planning.py`，结果写入 `validation/3d-planning-result.json`。真实传感器建图的上次结果在 `validation/hardware-mapping.json`。个人导航入口也使用 mode 3，接收 world 系踏面 XYZ，默认 `enable_motion:=true` 并初始化 SDK；用户提交目标后，实时输入和新轨迹检查通过即自动跟踪，不再调用 `/scan_navigation/execute`，也没有预览确认倒计时。发布目标即请求运动。影子实验需显式传 `enable_motion:=false`，检查通过后自动输出影子速度。使用方法见 [个人导航说明](docs/navigation.md)。楼梯自主执行仍待单独验证。

**第二阶段改为单个三维目标驱动的静态规划实验。** 起点由当前 LIO 自动读取，用户只指定一个目标点，不录制示教路线、不手填中间台阶点。`tools/check_3d_goal.py` 将起终两点适配到现有 `navi_mode=3` 的 `/initial_path` 接口，由 SCAN 内部生成初始引导和局部 B-spline。它保留原算法；这是最少引导的局部规划实验，不代表新增了寻找楼梯或选择跨楼层通道的全局规划器。原 `navi_mode=1` 目标接口仍锁定初始高度。

机器人开机后，以下命令均由用户手动执行。新开 ROS1 Noetic 终端，在确认没有重复采集实例后，保持机器人静止并启动仅规划入口：

```bash
cd /home/unitree/yichenwang/SCAN-Planner
bash tools/start_go2_3d_planning.sh foxglove:=true max_vel:=0.15 vis_height:=3.0
```

`vis_height` 只改变地图显示裁剪，单位是雷达上方的米数；不扩大融合范围、不改变碰撞判断，默认仍为0.3。第二终端进入 bash，加载同一项目和回环 master：

```bash
cd /home/unitree/yichenwang/SCAN-Planner
source tools/go2_mapping_env.bash
export ROS_MASTER_URI=http://127.0.0.1:11334
export ROS_HOSTNAME=127.0.0.1
unset ROS_IP
```

从**当前**地图选择已观测踏面或平台上的一个目标，取得 world 系 X/Y/Z。下面的 X/Y/Z 必须替换成该目标的实际坐标；LIO重启后重新选点。默认Z是踏面/平台高度，工具自动处理0.4m高度偏移；若给的是期望机身中心高度，则加 `--height-reference body`。

选点时，在Foxglove的3D面板将固定坐标系设为world，先只显示`/foxglove/cloud`以便点选。按`i`显示对象检查器，使用右侧箭头“选择”工具，点选水平踏面或可见平台中部的真实点云点，在所选点详情中读取`x/y/z`。当前预览保留了LIO点云的world坐标和实际XYZ数值，只降低点数与刷新率，因此无需再变换坐标。首轮选通道中部、已观测且在3m局部试验范围内的点，避开立面、扶手、台阶边缘与孤立噪点。

单位为米。Z是当前world中的踏面高度，不是离地高度、楼层编号或从台阶数量算出的相对抬升；world原点由本次LIO初始化决定，地面Z不保证为0。不要将测距工具给出的距离当成XYZ，也不要将空白处默认平面上的点击位置当成踏面坐标。该预览为0.1m体素抽样，首轮粗选后仍须结合原始观测核对目标踏面与机身余量。

```bash
# 先检查输入、地图边界和执行隔离；默认不发布目标
python3 tools/check_3d_goal.py --goal X Y Z

# 用户核对后，明确发布一次规划输入并等待候选轨迹
python3 tools/check_3d_goal.py --goal X Y Z --publish
```

首轮目标的三维距离限制为0.15–3m，且不得超过局部前瞻、当前地图和射线范围。工具拒绝明显陈旧输入、其他目标发布源、已知运动节点、速度发布者和未审核的B-spline订阅者；不启动驱动/控制器，不调用SDK，也不发送速度或停止命令。`Ctrl+C` 只退出此工具，用户启动的感知/规划入口继续运行。

Foxglove中观察 `/scan_planner_node/goal_point`（目标）、`global_list`（初始引导）和 `optimal_list`（优化后的轨迹）。结果保存在固定的 `validation/goal3d-result.json`，包含输入、源码哈希、首条新参考之后的候选B-spline采样、高度变化和端点偏差。占据目标可能被原算法回退到其他空闲点；检查 `planner_effective_goal`、`goal_adjustment_m` 和端点偏差，收到曲线不等于到达请求目标。

本阶段仍需人工核对路线对应的观测覆盖、未知空间、机身余量与支撑面。机器人静止时模式3的后续时间推进不代表实走进度，本工具只记录首条新参考之后的候选轨迹。2026-11-03工具通过Mac17项逻辑测试，并在Go2现有ROS上按用户授权提交一个实测踏面目标：退出0，生成11控制点的新B-spline，高度抬升约0.589m、终点偏差约2.21cm，目标未回退；没有连接执行器或验收运动。证据见`../workspace/feedback/static-goal3d/`。当前LiDAR路径不发送`/grid_map/sensor_pose_extrinsic`诊断话题，工具改用`/LIO/odom_imu`和活动外参计算射线起点。

纯离线测试：`python3 tests/test_3d_goal.py` 和 `python3 tests/test_go2_nav_guard.py`。无需ROS、传感器或SDK。完整工具索引见 [tools/README.md](tools/README.md)。

本次计算全部在Go2的Jetson上运行，Mac的Foxglove负责显示：

1. XT16 点云 `/lidar_points` 与机身原始 IMU `/go2/imu` 进入个人工作区的 Elevator-LIO，得到机身位姿和world系去畸变点云。
2. SCAN将点云融合为局部占据图，并按机身几何建立碰撞查询。
3. 目标工具读取当前机身起点。若用户给踏面目标`(x,y,z)`，则期望机身目标为`(x,y,z+body_height)`；工具自动组装接口要求的两个端点，不提供中间路线。
4. SCAN从这两个端点生成初始多项式引导，再进行局部碰撞搜索与B-spline控制点优化，考虑平滑、碰撞、引导贴合和速度/加速度可行性。`global_list`显示初始引导，`optimal_list`显示优化轨迹；初始引导本身不作为可通行结果。
5. 候选B-spline发布到`/planning/bspline`，工具采样并记录结果。该入口未连接执行器，轨迹不会自动转成机器人运动。

---

<div align="center">
  <h1>SCAN-Planner</h1>
  <h2>Spatial Collision-Aware Local Planning for Route-Guided<br/>Long-Range Quadruped Navigation</h2>
  <p align="center">
    Han Zheng,
    Zhe Chen,
    Yiwen Fu,
    Ming Yang,
    Tong Qin<sup>*</sup>
  </p>
  <a href="https://arxiv.org/abs/2606.19555" target="_blank"><img alt="Paper" src="https://img.shields.io/badge/Paper-arXiv-b31b1b?logo=arxiv&logoColor=white"/></a>
  <a href="https://www.bilibili.com/video/BV15a7P6UEXb/" target="_blank"><img alt="Video" src="https://img.shields.io/badge/Video-Bilibili-FB7299?logo=bilibili&logoColor=white"/></a>
  <a href="https://wuyi2121.github.io/SCAN-Planner/" target="_blank"><img alt="Project Page" src="https://img.shields.io/badge/Project_Page-Website-4A90E2?logo=googlechrome&logoColor=white"/></a>
  <br/>
</div>

<p align="center">
  <img src="assets/images/abstract_real.jpg" width="100%"/>
</p>

<p align="justify">
  SCAN-Planner is a spatial collision-aware local planner, providing a <strong>robust low-level planning foundation</strong> for various upper-level tasks, such as autonomous exploration and vision-language navigation.
</p>

## 🧭 System Overview

<p align="center">
  <img src="assets/images/framework.jpg" width="90%"/>
</p>

## 📢 News
- **[Jul. 29, 2026]**: CAD files for our [sensor layout](https://github.com/zhechen003/GO2-EDU-sensor_layout) are now available.
- **[Jul. 13, 2026]**: ROS2 support is now available from community! Thanks to [xiaoqi371317](https://github.com/xiaoqi371317) for contributing the ROS2 interface. Check out the [ros2-community](https://github.com/wuyi2121/SCAN-Planner/tree/ros2-community) branch.
- **[Jul. 9, 2026]**:  Release the main algorithm of **SCAN-Planner**.

## 🤖 Demonstrations

<table>
  <tr>
    <td align="center" width="50%">
      <img src="assets/gif/maze_compress.gif" width="100%"/>
    </td>
    <td align="center" width="50%">
      <img src="assets/gif/sshape_compress.gif" width="100%"/>
    </td>
  </tr>
  <tr>
    <td align="center" width="50%">
      <img src="assets/gif/terrain_compress.gif" width="100%"/>
    </td>
    <td align="center" width="50%">
      <img src="assets/gif/dynamic_compress.gif" width="100%"/>
    </td>
  </tr>
</table>

More videos and interactive demonstrations are available on the
<a href="https://wuyi2121.github.io/SCAN-Planner/" target="_blank">project page</a>.

## 🛠️ Installation

> Tested on Ubuntu 20.04 with ROS Noetic

**Step 1**. Install [Armadillo](http://arma.sourceforge.net/), which is required by **simulator**.
```
sudo apt-get install libarmadillo-dev
``` 

**Step 2**. Clone our repository and compile. 
```
git clone https://github.com/wuyi2121/SCAN-Planner.git
cd SCAN-Planner
catkin_make
```

## 🚀 Quick Start

Launch RViz in one terminal:
```
source devel/setup.bash && roslaunch scan_planner rviz.launch
```

Launch the algorithm in another terminal:
```
source devel/setup.bash && roslaunch scan_planner run.launch
```

## 🔧 Important Functions

The main launch options are defined in [`run.launch`](src/planner/plan_manage/launch/run.launch):

- `is_real_world`: set to `true` when running with real robot topics (body_pose_topic and sensor_pose_topic), and `false` when testing with the simulator.
- `navi_mode`: selects the navigation interface:
  - `1`: interactive 2D Nav Goal mode
  - `2`: keypoint-based multi-floor navigation; see [`tools/README.md`](tools/README.md)
  - `3`: reference-path tracking with local obstacle avoidance; see [`TravExplorer`](https://github.com/wuyi2121/TravExplorer)

  **Note: If the robot cannot climb stairs, increase the z height of body, keypoints or initial path.**
- `sensor_type`: select the sensing input. Use `lidar` for point-cloud sensors such as MID360, and `depth` for depth cameras such as RealSense D435.

Other algorithm-related parameters are listed in [`advanced_param.xml`](src/planner/plan_manage/launch/advanced_param.xml). The default settings are tuned for Unitree Go2 and should be adjusted when using a different robot platform.

## ⚙️ Optional
**local_sensing** provides CPU and GPU implementations: `pcl_render_node` and `opengl_render_node`.
The CPU version is built by default for better compatibility. To build the GPU backend, first install the dependencies:

```bash
sudo apt-get install libglew-dev libglfw3-dev libgl1-mesa-dev libglu1-mesa-dev
```

Then enable the GPU build option and compile:

```bash
catkin_make -DUSE_GPU=ON
```

The `use_gpu` option in [`simulator.xml`](src/planner/plan_manage/launch/simulator.xml) selects which sensing node to launch.

## 🔩 Hardware

To support the robotics community and enhance the reproducibility of our work, we provide CAD files for our [sensor layout](https://github.com/zhechen003/GO2-EDU-sensor_layout), available in ".SLDPRT" and ".STL" formats. These files can be opened and edited using Solidworks.

## 🤓 Acknowledgements
We would like to express our gratitude to the following projects, which have provided significant support and inspiration for our work:

- Our planner supports various high-level tasks, such as a cross-floor embodied exploration project [TravExplorer](https://github.com/wuyi2121/TravExplorer).

- Our localization module is based on [Elevator-LIO](https://github.com/xiaofan4122/Elevator-LIO), a robust multi-floor extension of [FAST-LIO2](https://github.com/hku-mars/FAST_LIO).

- Our framework builds on [EGO-Planner](https://github.com/ZJU-FAST-Lab/ego-planner), which achieves impressive performance in quadrotor local planning.

- Our map representation is inspired by [ROG-Map](https://github.com/hku-mars/ROG-Map), a high-performance robot-centric mapping framework.

- Our simulator is adapted from [MARSIM](https://github.com/hku-mars/MARSIM), with map generation from [Mockamap](https://github.com/HKUST-Aerial-Robotics/mockamap) and trotting motion from [Leg-KILO](https://github.com/ouguangjun/Leg-KILO).


## 📚 Citation

```bibtex
@article{zheng2026scan,
  title={SCAN-Planner: Spatial Collision-Aware Local Planning for Route-Guided Long-Range Quadruped Navigation},
  author={Zheng, Han and Chen, Zhe and Fu, Yiwen and Yang, Ming and Qin, Tong},
  journal={arXiv preprint arXiv:2606.19555},
  year={2026}
}
```

## ⚖️ License

This project is licensed under the Apache License 2.0. See [LICENSE](LICENSE) for details.
