# XYZ-Planner · 三维局部轨迹规划

XYZ-Planner 沿引导路线联合优化三次 B 样条的 X、Y、Z 控制点，支持连续滚动重规划与整程求解。轨迹由 SCAN 闭环跟踪器转换为机体系水平速度和偏航角速度。

## 在自己的高程图上运行

| 模块 | 职责 |
|---|---|
| [mapping](mapping/terrain.py) | 接收单层高程图和起终点，计算支撑区域、净空和 A* 引导线 |
| [planner](planner/) | 联合优化 XYZ，生成整程轨迹或连续衔接的局部窗口 |
| [controller](controller/) | 计算样条位置、速度，调用 SCAN 的闭环跟踪函数 |
| [interfaces](interfaces/navigation.py) | 组织规划和跟踪，接受外部位姿，返回机体系速度。策略观测缩放独立放在 [isaac.py](interfaces/isaac.py) |

在 `XYZ-Planner/` 下使用 Python 3、NumPy、SciPy。跟踪还需要 C++14 编译器和 Eigen 3，首次创建跟踪器时自动编译。以下例子用 5 m 平地生成第一个窗口并计算一次跟踪输出。所有数据都留在当前进程，不连接 ROS、仿真器或机器人。

```python
import numpy as np
from interfaces.navigation import plan_xyz, make_tracker
from mapping.terrain import Terrain

grid = Terrain(
    origin=(-1.0, -1.0), elevation=np.zeros((281, 81)),
    start=(0.0, 0.0, 0.0), goal=(5.0, 0.0, 0.0), resolution=0.025,
)
plan = plan_xyz(grid, rolling=True)
print(plan["solve"], plan["metrics"]["failed"])
if plan["solve"]["status"] == "ok":
    tracker = make_tracker(plan, grid)
    step = tracker.step(xyz=(0.0, 0.0, 0.40), yaw=0.0, dt=0.02)
    print(step.reference, step.command)
```

- `elevation[ix, iy]` 的单位为米，`origin` 是第一格中心的 XY。当前只接受 2.5 cm 栅格，未知区域填 NaN 或负无穷。起点和终点是地面 XYZ。地形和起终点在本次跟踪期间保持不变。
- `rolling=False` 一次求解整程。滚动版本每轮传入同一坐标系的实测机身 XYZ、弧度制偏航角和秒制时间步，复用同一个 tracker。返回值 `command` 为机体系 vx、vy（m/s）和偏航角速度（rad/s）。`finished` 表示跟踪结束。初始路径不可行会抛出 `mapping.terrain.Rejected` 或返回 rejected，接续失败会抛出 `planner.rolling.ReplanFailed`。
- 本接口使用固定地图、同步求解和输入的位姿。未提供实时点云建图、ROS 运动节点、SDK 下发或实机保护。几何警告和仿真到达都不代表实机验收。

### 独立导出

在仓库根目录执行，目标必须为新目录。整个导出目录可移到另一台已装上述依赖的机器。里面的 `SCAN-Planner/` 仅含复用的三个控制头文件、两份 XML 配置和许可证，请与 `XYZ-Planner/` 保持并列。无需安装 ROS 或下载场景资产。

```bash
python XYZ-Planner/export_runtime.py XYZ-Planner/runtime/standalone
cd XYZ-Planner/runtime/standalone/XYZ-Planner
python -B test_runtime.py
```

## 仿真评测

当前评测使用 [Urban Stairs](../stairs-benchmark/) 的 OBJ、起终点和仿真真值位姿。地形模块从网格构建单层高程图并计算 A* 引导路线。分段 SCAN 对照使用同一引导线、跟踪器和 Isaac Lab 运动策略。接入其他环境时需要提供相应的地图、位姿和目标输入。

| 选项 | 行为 |
|---|---|
| `--planner xyz-rolling` | 按跟踪状态更新局部轨迹 |
| `--planner xyz` | 整程求解 XYZ 样条 |
| `--planner scan` | 按引导线分段调用 SCAN |
| `--planner both`（默认） | 分别运行整程 XYZ 和分段 SCAN |

### 直接对照

在 Local-Navigation 根目录执行。[compare.py](compare.py) 保留原命令，转入 [评测入口](../stairs-benchmark/compare_navigation.py)。已有 [stairs-benchmark](../stairs-benchmark/) 仿真环境时，把下方的 /data/go2-runtime 换成实际安装位置。环境需要 C++14 和 Eigen 3。已安装系统 libeigen3-dev 时可直接用，也可以设置 EIGEN_INCLUDE 指向含 Eigen/Core 的目录，或在虚拟环境中安装 cmeel-eigen。

```bash
source stairs-benchmark/env.sh /data/go2-runtime
python XYZ-Planner/compare.py --simulate --out stairs-benchmark/runs/xyz-scan
```

默认按[场景清单](../stairs-benchmark/urban/assets/catalog.json)顺序处理所有场景，种子为 42。Urban Stairs v1 共 32 个场景，每个场景有上下行两个方向、两个规划器，共 128 个规划请求。每个方向使用该方向的第一个候选起点，终点取反方向的第一个候选点。P03、R01、R04 的其他候选点不计入本轮。

每条能进入仿真的轨迹会启动一个独立的 Isaac Lab 进程。目录须为新路径。只看转角可加 `--scenes L02 U02`，只跑某一座的上行可加 `--scenes L02 --planner xyz --direction up`。

首次安装使用 Linux x86_64、Python 3.12、Git LFS 和支持 CUDA 12.8 的 NVIDIA 环境。仅在尚无运行环境时执行 `bash stairs-benchmark/install.sh /data/go2-runtime`，安装目录需为空且尚未创建。该脚本固定 go2_rl_lab、Newton 和 mixed 82.5k 权重。它不安装系统编译工具和 Eigen。

### 已知地图上的连续滚动规划

单独选择 `xyz-rolling`。默认的 `both` 仍运行分段 SCAN 和整程 XYZ。以下命令在已加载上述环境的 Linux 服务器上运行，省略 `--scenes` 时使用全部场景。

```bash
python XYZ-Planner/compare.py --planner xyz-rolling --simulate --out stairs-benchmark/runs/xyz-rolling
```

- [rolling.py](planner/rolling.py) 使用同一张完整地图与 A* 引导线。根据仿真机身 XY 在当前分支上的进度，沿引导线三维弧长向前看 3.5 m。参考点相对本段起点的三维位移达到 1 m 且机身有进展时，重新求解局部 XYZ 样条。进度不超过参考点的投影。转向冻结时暂停推进，窗口覆盖总终点后跟踪末段至结束。
- 新窗口从旧参考曲线继承位置、速度和加速度，跟踪器保留航向锁存和累计参考时钟。分段 SCAN 和滚动 XYZ 共享中间目标切向水平速度 0.32 m/s，仅作为窗口末端的边界条件。最终目标速度和加速度均为零。若接缝处固定的两个速度控制点超过限值，继续跟踪当前有效参考，下一帧重试。节点间隔调整后重建端点并重新求解，复查导数控制点上限。窗口过期或续接失败记为 `replan_failed`。
- 仿真在两帧之间同步求解，求解耗时记入日志，期间物理时钟暂停。启动、转向冻结和终点停留等累计允许 12 秒，另按引导线三维长度除以 0.32 m/s 再加 12 秒设置整轮上限。当前依赖完整地形与真值位姿，未模拟传感器延迟或异步求解。
- `--prepare-only` 只解首窗。`plan.json` 内含完整引导线，`duration` 和 `reference.csv` 只描述首窗。完整仿真的 `rollout/rolling.json` 保存每窗控制点、节点、优化耗时、接缝误差、整窗告警与实际使用时长。参考质量按实际跟踪过的前缀统计，未走完参考时 `reference_pass` 留空。被替换的尾段仍可能影响航向前视。逐帧参考和控制指令见 `rollout/trajectory.npz`。

### 无 GPU 的离线检查

Python 3.9+、NumPy、SciPy、C++14、Eigen 3 即可准备轨迹，单元测试还需要 trimesh。默认只生成轨迹。下面的命令均不启动物理仿真。

```bash
python XYZ-Planner/compare.py --prepare-only --out stairs-benchmark/runs/xyz-cpu
(cd XYZ-Planner && python -B -m unittest -v test_xyz test_rolling)
```

## 查看结果

- `comparison.json` 给出每组请求、规划、几何检查、完成仿真与成功次数。成对结果只计入两个规划器都完成物理评估的同一场景、方向和种子。未进入仿真的失败保留在请求总数。
- `summary.csv` 逐行区分 planning、reference_pass、simulation、success。success 空白表示没有物理结果。规划拒绝、环境错误、物理失败分别记录。plan_s 是准备单个候选的耗时，含导出和子进程开销，不含公共 A* 与编译。
- 例如 `U02/up/guide.csv` 是公共引导线。`U02/up/xyz/` 和 `U02/up/scan/` 保存 result.json。解出的轨迹另存为 plan.json 和 reference.csv。SCAN 子目标、每次重试和日志也保留在对应目录。
- 完成仿真后查看 `rollout/summary.json` 与 `rollout/trajectory.npz`。后者包含实际位姿、足端、接触力、命令、参考 XYZ、跟踪器时钟及转向冻结标志。上行与下行均按资产中的起点、朝向和终点比较。[到达判定](../stairs-benchmark/README.md#go2-闭环回放的到达判定)检查目标水平误差、楼层、保持两秒、末秒足端位置、倾角与位移。终点不要求固定航向，四足承重仅作诊断。

[time_spline.h](controller/time_spline.h) 用控制点和节点时间计算每帧参考位置及其导数。它只负责样条求值，跟踪器用水平参考速度和位置误差计算指令。

### 评分约定

planning 为 ok 表示有可用于仿真的候选。缺少可达支撑、侧向包络越界、求解器未收敛、速度或加速度超限、拼接位置跳变超过 10 cm 时不运行。两组都将高度偏差、坡度和竖向净空超限记入 flags 并令 reference_pass 为假，允许在隔离仿真中观察策略是否还能通过。不可将这些候选用于真机。XYZ 的优化目标与几何检查相关，不能单用 reference_pass 判断算法优劣。优先比较完整请求集和配对仿真成功率，并结合实际轨迹、耗时、转向冻结和误差解释。

## 速度参数与对照范围

三个模式共用 [SCAN 集成入口](../SCAN-Planner/tools/go2_navigation.launch) 和 [规划参数](../SCAN-Planner/src/planner/plan_manage/launch/advanced_param.xml) 的仓库默认值。[limits.py](planner/limits.py) 在本地解析 XML，给 C++ 仿真适配器和两个 XYZ 求解器提供同一组参数。不会连接 ROS 或读取设备的临时覆盖值。

| 环节 | 三个模式的参数 |
|---|---|
| 优化罚项 | 水平合速度与竖向速度绝对值各 0.90 m/s，加速度各轴 0.50 m/s² |
| 触发时间调整的控制点检查 | 速度 1.3501 m/s，加速度各轴 0.7501 m/s²，含 50% 容差及数值余量 |
| 最终参考 | 水平合速度硬上限 0.90 m/s，含额外容差的三维速度和加速度复查上限分别为 1.90 m/s、1.50 m/s² |
| 闭环指令 | 水平合速度上限 1.00 m/s，偏航角速度绝对值上限 1.00 rad/s |

优化罚项与最终复查的阈值不同。控制器在前馈速度上叠加位置误差反馈，再限幅。仿真输出在 config.json 和 plan.json 记录 scan_limits，summary.csv 记录参考速度和加速度峰值。旧评测曾在导出时额外限速，新旧结果按各自配置分开比较。中间目标速度由仿真对照指定，真机 SCAN 状态机按全局轨迹导数和制动距离选取局部终速。

## 实现与比较边界

1. [评测适配器](../stairs-benchmark/urban_planning.py) 将 OBJ 栅格化到 2.5 cm，再交给 [terrain.py](mapping/terrain.py)。对超过 20 cm 的相邻高差切断连接，从起点提取可达支撑面。双圆柱半径 25 cm，前后偏移 18 cm。A* 避开断边与缺失区域，在台阶上惩罚横切，自动构造公共路线。没有读取模型颜色、物体类别或中间途经点提示。
2. [optimizer.py](planner/optimizer.py) 在约 18 cm 间隔采样引导线。首尾各三个控制点固定，其余控制点的三个分量都交给 L-BFGS-B。每次迭代重新查询当前 XY 对应的高度、净空和侧向距离。高度残差为 `z − H(x,y) − 0.40`，导数包含水平地形梯度。代价还包括平滑、偏离引导线、速度、加速度、坡度与碰撞。转向会改变双圆柱的位置，求导时包含这项变化。
3. [scan_baseline.py](../stairs-benchmark/scan_baseline.py) 从同一 A* 路径按弦误差和高度变化划出局部目标，间隔至多约 2.75 m，在 5 cm 静态体素图上实际调用仓库 [reboundReplan](../SCAN-Planner/src/planner/plan_manage/src/planner_manager.cpp)。中间目标考虑前后净空。首次拒绝时允许提高 5 cm 的中间参考高度并重新分段一次，起终点不变。两次都拒绝则记录失败。SCAN 使用自身的线性 Z 初始化、避障、优化和时间重分配。该对照是共享地形引导的分段 SCAN，不包含 ROS FSM、实时滚动重规划、定位漂移或真机执行器。各段可能有小幅接缝，速度和加速度的段内界限不保证接缝连续。
4. 分段 SCAN 保留 C++ 输出的时间节点。XYZ 按自身 0.18 m 采样间隔与 SCAN 的时间步长公式初始化，当前为 0.24 s。整程 XYZ 按导数控制点检查伸长时间，滚动版在必要时重新求解以维持接缝连续。两者采用相同的速度配置，采样、优化代价和重分配时间的实现仍有差异。仿真以 50 Hz 经过同一个 [trackStep](../SCAN-Planner/src/planner/plan_manage/include/plan_manage/closed_loop_tracking.h)，跨 SCAN 子段持续前视，保持同一航向锁存状态。Z 不直接作为速度命令。
5. 当前假设平滑地形上方 40 ± 8 cm、最大坡度 30°、前后包络中心竖向净空 16 cm。优化时对平滑包络额外预留 2.6 cm，侧向目标余量 5 cm。密集采样按未平滑的栅格复查。参数是实验假设，几何检查不保证落足、稳定性或承载能力。

可选场景见 `python XYZ-Planner/compare.py --help`。L01、L03、U01、U03 等陡梯可能超出上述假设，I01 有超门限级差，O01 可能无足够宽的通道。重叠梯段超出当前单层高度图的表达能力。C02 也会进入评测，当前地图会将上下平台判为不连通。两个规划器共用该地图与引导线，因此两组都会记录 `disconnected_support` 并继续下一场景。这类记录表示公共地形处理失败，不能直接归因于样条优化器。
