# Go2 楼梯基准 · Urban Stairs v1

[Urban Stairs v1](urban/) 是局部规划器评测的首个正式场景集，共 **8 类、32 个场景**。场景编号和上下楼候选起点以[资产清单](urban/assets/catalog.json)为准。

预生成的 USD、OBJ、[离线图录](urban/assets/index.html)和 [Rerun 三维预览](urban/assets/urban-v1.rrd)均随 Git 保存。换机器时按[恢复与校验说明](urban/README.md)检查文件，无需重新建模。

## 用 SCAN 跟踪楼梯规划器的轨迹

[track.py](track.py) 是独立的闭环实验入口。它调用 [Stair-Height-Planner](../Stair-Height-Planner/) 生成完整直梯参考，按资产清单加载原始三角网格，逐帧用 Isaac Lab 的机身位姿真值反馈，调用与 ROS 节点共享的 [SCAN 跟踪函数](../SCAN-Planner/src/planner/plan_manage/include/plan_manage/closed_loop_tracking.h)。它不会加载 ROS、LIO、Unitree SDK 或真机执行器。

在已按下文配置的 GPU 服务器上，从本目录执行。另需 C++14 和 Eigen 3，可安装系统包 `libeigen3-dev` 或在虚拟环境中安装 `cmeel-eigen`。

```bash
source env.sh /data/go2-runtime
python track.py --scene S02 --direction both --out /data/runs/s02-tracking
```

输出目录须为新路径。`--direction` 可选 `up`、`down`、`both`。另支持 I02、I03 和 straight_stairs_001。S01 与 I01 在默认几何约束下会被拒绝。任一所选方向被拒绝时保留计划诊断，不进入物理仿真。尚未在 GPU 上验收此闭环入口。

仅检查计划、编译与跟踪器输入时，可在 CPU 上运行下列命令。第一条无需 Isaac Lab。回归测试中的网格检查需要 trimesh。

```bash
python3 -B track.py --scene S02 --prepare-only --out /tmp/s02-plans
python3 -B -m unittest -v test_scan_tracking
```

### 对照与判读

1. `plans/{up,down}/plan.json` 保存样条及参数。每个方向单独启动物理进程，预热 0.7 秒。仿真以策略步长 20 ms 更新跟踪，ROS 定时器仍为 10 ms。两端使用相同的前瞻、速度前馈、XY 位置反馈、航向滞回、合速度和偏航限幅。旋转时冻结样条时钟。
2. `{up,down}/trajectory.npz` 记录每步的机体系 `command`、`controller_time`、`reference_xyz`、`frozen` 以及实测位姿与足端信息。动作前的反馈对应同下标状态。策略输入使用锁定版 [SingleObsCfg](https://github.com/wty-yy/go2_rl_lab/blob/6c95d9feef4814c25eb6536e61bb38e1d1d718d4/source/go2_rl_lab/go2_rl_lab/tasks/mixed/env_cfg.py#L363-L368) 的通道缩放。Z 只用于参考、规划复核和误差分析。
3. 到达后保持两秒。查看各方向 `summary.json` 的 `success`、`checks`、`xy_error_m`、`frozen_ticks` 和 `end`。直梯评分复用足端越过末级、支撑、姿态与停稳条件，附加终点水平误差检查。仅适用于以上单直梯。原来的程序化直梯渲染器无法准确还原 Urban 模型。
4. 想比较同一段运动更贴合哪条高度曲线，运行下列命令。比较使用实际 X，相同 XY 与时间节点下，只改变 Z 不会改变这个跟踪器的输出。通过性变化还需要来自可行性筛选、平面绕行或时间分配变化。不要将高度拟合误差的改善直接解读为爬楼成功率的改善。

```bash
python ../Stair-Height-Planner/isaac.py compare \
  --plan /data/runs/s02-tracking/plans/up/plan.json \
  --poses /data/runs/s02-tracking/up/trajectory.npz
```

## 附：Go2 直行自检（不计入基准）

下方 `benchmark.py` 仅使用单座直梯检查仿真环境和运动策略，输出标记为 `straight-smoke`。它的直行控制器与评分不适用于 Urban Stairs，不能直接传入 `urban/cases.json`。

这里测试的是给定直行速度时 Go2 的上下楼与停稳能力，**没有接入 SCAN、感知或实机控制**。物理仿真在 Isaac Lab 3 / Newton MJWarp 上运行，不需要 Isaac Sim 桌面。MuJoCo 仅用来按关节名称重建姿态，不再次积分。

## 在另一张 GPU 上使用

Linux x86_64，Python 3.12（含 venv）、Git LFS、可用的 NVIDIA 驱动和 CUDA 12.8 版 PyTorch。MP4 另需 EGL、DejaVu 字体和 NVIDIA 的图形库。以下命令在本目录运行，运行环境和输出均可放在仓库之外。

```bash
# 第一次安装，路径必须尚不存在；不自动安装驱动或系统包
bash install.sh /data/go2-runtime
source env.sh /data/go2-runtime
python -m unittest -v
python benchmark.py --out /data/runs/straight-001
# 只跑一个方向，另存到新目录
python benchmark.py --direction down --speed 0.8 --seed 42 --out /data/runs/down-002
```

已配置的环境也可直接提供 GO2_LAB（[Go2 RL Lab](https://github.com/wty-yy/go2_rl_lab) 的 lab3.0，固定提交见 install.sh）和 GO2_POLICY（mixed 82.5k 的 TorchScript，启动校验 SHA-256）。权重、机器人模型和第三方代码从上游获取，遵循各自许可。本项目不分发这些文件。必须保留上游仓库内的 RSL-RL 3.3.0，不能换成 Isaac Lab 元数据默认的 5.x 版本。新硬件先运行上下楼冒烟测试，不能假设跨机器或同一 seed 的轨迹逐帧一致。

## 资产与流程

- 真源是 [场景 JSON](scenes/straight_stairs_001.json)。米制，Z 向上，沿 +X 上楼，原点位于首末级边缘的水平中点。8 次抬升 × 0.15 m，中间 7 段踏面 × 0.30 m，宽 2 m，上下平台各 3 m。生成器构造单个封闭碰撞网格。参考 [OBJ](assets/straight_stairs_001.obj) 可直接查看，评测由 JSON 重新生成。
- 改尺寸请新建 JSON 并指定新 id。可单独用 `python scene.py --scene scenes/straight_stairs_001.json --out /tmp/stairs.obj` 导出，或传给 `benchmark.py --scene ...`。改变长度时注意固定的 14 s 时间上限。
- 由边缘外 1.20 m 正对楼梯生成。关闭配置中的随机化和观测噪声，静止 0.70 s，再用 0.8 m/s 前进，机身越过末级 0.95 m 后给零速 2 s。单帧观测 45 维，速度写入第 6:9 通道（前向乘 0.5），策略输出 12 维关节动作，控制 50 Hz。
- [判定](score.py)：必须完成 2 s 停车；最后 1 s 四脚均在末级之后、梯宽内、距平台高度小于 0.12 m，每只脚至少一次 Fz > 2 N。同期最大倾角 < 25°，机身 XY 极差向量的模 < 0.20 m。越界、提前终止、超时均算失败。不要把程序异常或不完整记录算作失败样本。

## 保存与回放

新目录含 scene.json、manifest.json（参数、代码摘要、环境版本和完成状态）、每方向日志及 up/、down/ 下的 summary.json、stairs.obj 和 trajectory.npz。判断成功看 summary.success，不能只看进程返回值。轨迹按 50 Hz 记录 time、xyz、quat_xyzw、q、feet、forces，以及每次控制的 obs、action、command。初始状态在第 0 帧；自动重置的终止帧不写入，最后一次动作可能没有对应的新姿态。

默认不录视频、不下载到本机。需要时从轨迹单独导出：

```bash
MUJOCO_GL=egl python render.py /data/runs/straight-001/up --out /data/runs/straight-001/up.mp4
```

运行记录不提交到 Git，释放云实例前另外备份需要的原始轨迹与清单。

## Rerun：在浏览器查看实时仿真或已有轨迹（可选）

1. 在 GPU 主机上激活上述环境，运行以下命令。服务仅监听服务器的回环地址，保留此终端，或在自己的 tmux 会话中运行。不要把这两个端口暴露在公网上。

```bash
uv pip install -r requirements-viewer.txt
bash viewer.sh
```

2. 在 Mac 新开终端（将最后的 SSH 别名换成实际服务器，可另加 `-p 端口`）。只要 SSH 隧道和服务器仍在运行，就能打开 [Rerun Web Viewer](http://127.0.0.1:9090/?url=rerun%2Bhttp%3A%2F%2F127.0.0.1%3A9876%2Fproxy)。关闭隧道不会终止仿真。

```bash
ssh -NT -o ExitOnForwardFailure=yes \
  -L 127.0.0.1:9090:127.0.0.1:9090 -L 127.0.0.1:9876:127.0.0.1:9876 gpu-host
```

3. 在 GPU 主机另一个终端激活环境，按需选用：

```bash
# 边仿真边查看，仍以本次输出的 NPZ 和评分为准
python benchmark.py --live --out /data/runs/live-003
# 或者从已有轨迹载入网页，不启动 Isaac Lab、不重跑物理
python viewer.py /data/runs/straight-001/up
python viewer.py /data/runs/straight-001/down
# 或者离线导出独立 RRD，不需要启动 viewer.sh
python viewer.py /data/runs/straight-001/up --rrd /data/runs/up.rrd
rerun rrd verify /data/runs/up.rrd
```

在 Recordings 中选择方向，沿 sim_time 拖动。青色曲线为机身轨迹，足端颜色对应 FL/FR/RL/RR 四足竖向力；同时显示俯仰（抬头为正）、横滚、侧移 Y 和高度 Z。网格为静态数据，随时间更新各连杆位姿。渲染及网络会影响墙钟耗时，不能用播放速度评价性能。

Rerun 服务只做临时缓存（256 MiB），重启或缓存淘汰后可从 NPZ 重新载入。单独导出的 RRD 内含机器人外观数据，文件通常比 NPZ 大；仅在需要独立查看时导出，用匹配版本的 Rerun 打开。换 GPU 时重新激活运行环境、启动服务并更换 SSH 目标即可，不必重新建模。
