# Stair Height Planner · 楼梯机身高度规划

本项目独立编译，不依赖 SCAN 工作区。第一阶段只修改三次 B 样条的 Z 控制点。仿真提供起点地面高度和沿途的完整地面剖面，起点机身中心位于地面上方 0.40 m。坐标沿楼梯纵向 X 展开，地形在 Y 方向保持一致。正向从左往右，反向从右往左。相同的 XY 轨迹可能在同一时刻具有不同的 Z。这里没有 ROS、SDK、运动策略和传感器输入。

## 在 Isaac Lab 中验证参考高度

要让策略闭环跟踪，请使用 [闭环跟踪指南](#闭环仿真)。该入口自动生成计划，并使用 SCAN 的共享 C++ 跟踪函数。下文的 `isaac.py` 可独立导出和分析曲线。

从仓库根目录进入 `Stair-Height-Planner`。Python 3.9+、C++14 和 Eigen 3 即可生成轨迹。在 Linux 上可用系统的 `libeigen3-dev`，或在现有虚拟环境执行 `python -m pip install cmeel-eigen`。也可以显式设置 `EIGEN_INCLUDE` 指向含有 `Eigen/Eigen` 的目录。导入 NPZ 记录时需要 NumPy。

```bash
cd Stair-Height-Planner
python3 -B isaac.py export --scene S02 --direction both --out runtime/s02
```

程序从 [Urban Stairs 的资产清单](../stairs-benchmark/urban/assets/catalog.json) 读取候选起点 0，核对 OBJ 和 USD 摘要，从 OBJ 提取纵向剖面，生成 `runtime/s02/up/` 和 `runtime/s02/down/`。输出目录须为新路径。独立检出本项目时，可用 `--benchmark /path/to/stairs-benchmark` 指定资产目录。

| 场景 | 目前的默认结果 |
| --- | --- |
| S02、I02、I03 | 上下行均可导出 |
| S01 | 前后净空与参考高度带冲突 |
| I01 | 单级 21.1 cm，高于实验上限 20 cm |
| straight_stairs_001 | [直梯自检](../stairs-benchmark/benchmark.py)的上行与下行均可导出 |

其余场景需要转弯、避障或多层地形处理，第一阶段未覆盖。被拒绝时退出码为 2，在方向目录的 `plan.json` 中查看 `solve.status`、冲突处的资产局部 X 和超出的米数。不会输出可跟踪的 CSV。

### 仿真接口

- `plan.json` 保存三次样条的时间节点、三维控制点、场景、方向、两端地面坐标、资产摘要和几何复核结果。起终点机身高度等于对应地面高度加 0.40 m。
- `reference.csv` 从 0 秒开始，按 50 Hz 采样并补齐终点。末段可能短于 20 ms。列为 `time,x,y,z,yaw_deg,vx_world,vy_world,z_linear`，单位是秒、米、度和米每秒。`z_linear` 为相同 XY 下的端点线性高度基线。S02 全程约 17.11 秒，需另留启动和停稳时间。
- 所有位置都在资产自身坐标系中。放到带平移或旋转的环境里时，对位置施加同一刚体变换，速度只旋转。下楼时资产 X 减小，朝向 180°，机身前向仍为正。仿真记录应先逆变换回资产坐标系。
- 在本项目目录可直接按仿真时刻查询 `reference(plan, t)`，起步后开始计时。输出为几何参考，Z 用于碰撞复核和对比实际机身高度。没有垂向速度指令。只替换 Z 且保持相同 XY 和控制器时，策略收到的平面指令可能完全相同。

```python
import json
from pathlib import Path
from isaac import reference

plan = json.loads(Path("runtime/s02/up/plan.json").read_text())
point = reference(plan, 1.5)
print(point)
```

### 用实测机身位姿比较两种高度

在仿真端保存同一方向的资产坐标系记录，使用 CSV 列 `time,x,y,z` 或 NPZ 数组 `time[N]`、`xyz[N,3]`。记录从候选起点附近开始，时间严格递增。将路径换为自己的记录。

```bash
python3 -B isaac.py compare --plan runtime/s02/up/plan.json --poses /data/s02/up/trajectory.npz
```

按实际 X 插值两条高度曲线，误差按实际纵向行程加权，避免把步速差计入高度误差。查看 `z_rmse_m`、`linear_z_rmse_m`、`longitudinal_coverage`、`skipped` 和 `max_abs_y_m`。只覆盖部分路线时，误差仅代表已走过的部分。这个比较不判定足端接触或任务成功。

仓库原有 `stairs-benchmark/benchmark.py` 使用固定速度和单独的 `straight_stairs_001` 场景。要复用它生成的记录，可用以下命令。不要把它生成的记录与 S02 对齐。上述导出和对比均不启动物理仿真，也不会自动改写仿真控制器。

```bash
python3 -B isaac.py export --scene straight_stairs_001 --out runtime/smoke
python3 -B isaac.py compare --plan runtime/smoke/down/plan.json --poses /data/runs/straight-001/down/trajectory.npz
```

## 复跑离线对照

在本目录执行。独立检出时 `run.py` 和 `test_height` 使用固定样本，`test_isaac` 还需要同级楼梯资产。

```bash
python3 -B run.py --sweep
python3 -B -m unittest -v test_height test_isaac
```

用浏览器打开生成的 `runtime/index.html`。同目录的 `metrics.csv` 含各组指标，`trajectories.json` 含原始控制点、完整时间节点、两组优化后的 Z 控制点和抽样曲线。`--sweep` 额外生成五档平滑权重对比 `smoothness.csv`。用 `python3 -B run.py --degrees 25 --smooth 0.10` 调参时，非默认配置输出到 `custom/`，保留默认报告。

## 实验分组

- `scan` 用过去离线调用 SCAN 的 `reboundReplan` 成功生成的 9 条三维样条。比较时沿用每条曲线原有的 XY 控制点与节点向量。输入包含原规划源码摘要。复跑时另核对原轨迹的占据命中数。
- `isolated` 覆盖同批实验中没有生成轨迹的 7 个方向。借用相应方向的平地 XY 和时间节点，基线用起终点线性高度。只检验高度模块。原规划失败仍保留在输入中。
- `urban` 从 Urban Stairs v1 的 S01、S02、I01、I02、I03 三角网格提取中线真值，截取上下行候选起点之间的区间，平移到左端 X=0。沿中线生成两端静止、巡航约 0.48 m/s 的共同水平样条，基线为端点线性高度。未纳入扶手、侧向障碍、旋转楼梯或物理接触。
- `control` 将相邻两级合成单级 0.30 m，检验拒绝逻辑。

[输入](cases.json)内含小型固定样本和来源摘要。正常复跑无需访问外部数据。有原始存档且需要重建输入时可执行 `python3 -B fixtures.py --archive /path/to/stair-study/results`，程序还会从同级的 `stairs-benchmark/urban/assets` 读取对应 OBJ，按清单验证 SHA-256。

## 算法

[求解器](height_qp.h)从项目内的 [TimeSpline](time_spline.h) 取得时间基函数及导数。固定首尾各三个 Z 控制点，让平台起终点垂向速度和加速度为零。该边界只适合完整平台间轨迹，滚动重规划还需接入上一段末状态。

令 `x(t), y(t)` 固定，`z(t) = B(t) q`。阶梯地面 `g(x)` 在前后各 0.30 m 区间取平均，得到平滑支撑面。斜坡直接使用原表面。目标高度 `r` 等于支撑面加 0.40 m。在每个节点间隔内用 20 个中点计算带水平行程权重的拟合项。

```text
min  Σ Δsᵢ (B(tᵢ)q − rᵢ)² + λ Σ (qⱼ₋₁ − 2qⱼ + qⱼ₊₁)²
```

默认平滑权重 λ=0.25，由本组场景比较得到，尚未在独立数据上验证。约束参数用于验证设计，均未标定为 Go2 的运动能力。

| 检查 | 实验设定 |
| --- | --- |
| 支撑高度 | 与平滑参考相差不超过 8 cm |
| 前后净空 | 机身中心 Z 不低于纵向前后 43 cm 范围内最高地面加 16 cm。43 cm 来自 18 cm 中心偏移加 25 cm 半径 |
| 坡度 | 垂向速度绝对值不超过纵向速度绝对值乘 tan(30°)，对存在 Y 偏移的路线较保守 |
| 单级 | 绝对高差超过 20 cm 时提前拒绝 |
| 空间加速度 | 在各时间节点给 Z 分配水平加速度剩余的三维预算，上限 1.50 m/s² |
| 速度复查 | 水平 0.90 m/s，三维 1.90 m/s，与本次存档的规划检查一致 |

按时间节点、纵向速度和加速度零点、地形分界切段。每段内参考高度和净空下界为 X 的仿射函数，利用 Bernstein 系数的凸包性质施加充分条件。速度差约束用二次系数，位置用三次系数。QP 采用 Hildreth 对偶迭代，未收敛单独报告为 `unresolved`。达到迭代上限、边界条件冲突或保守充分条件不满足，均不能据此判定机器人无法通过。

## 解读

评价每条轨迹时重新调用项目的 `evaluateDeBoorT` 和 `getDerivative`，以 2,001 个等时刻样本复查。平滑参考误差和原始地面误差均按水平行程加权。离散占据检查复用原离线实验的 5 cm 体素规则，在沿 Y 不变的地形上投影膨胀偏移，并按朝向检查机身前后两个中心。一次连续接触可以命中多个样本。净空余量等于机身中心高度减去前后最高地面再减去 16 cm。

对照实验从优化中删除前后净空下界，复核时仍使用相同的完整判据。表中可查看被复核拒绝的对照解。只有 `solve.status == "ok"` 代表通过本次几何检查。阶梯边界处即使没有占据命中，也可能几乎耗尽净空余量。当前试验无法验证足端可达性、闭环跟踪和实机通过性。

## 闭环仿真

[track.py](../stairs-benchmark/track.py) 生成直梯参考，使用仿真机身位姿和 [SCAN 共享跟踪器](../SCAN-Planner/src/planner/plan_manage/include/plan_manage/closed_loop_tracking.h) 驱动 Go2。它不启动 ROS、LIO 或实机 SDK。默认可运行 S02、I02、I03 和 `straight_stairs_001` 的计划准备；任一所选方向被拒绝时只保留诊断，不启动仿真。闭环入口尚未在 GPU 上验收。

<details>
<summary>安装、直梯自检、跟踪与回放命令</summary>

从仓库根目录进入 `stairs-benchmark/`。仅准备计划需要 Python、C++14 和 Eigen 3；网格测试另需 trimesh。

```bash
cd stairs-benchmark
python3 -B track.py --scene S02 --prepare-only --out /tmp/s02-plans
python3 -B -m unittest -v test_scan_tracking
```

物理仿真使用 Linux x86_64、Python 3.12、Git LFS、NVIDIA 驱动及 CUDA 12.8 版 PyTorch。[安装脚本](../stairs-benchmark/install.sh) 固定 Go2 RL Lab、mixed 82.5k 策略和 RSL-RL 3.3.0。安装和输出均须使用新目录。

```bash
bash install.sh /data/go2-runtime  # 首次安装
source env.sh /data/go2-runtime
python benchmark.py --out /data/runs/straight-001
python track.py --scene S02 --direction both --out /data/runs/s02-tracking
```

[直梯自检](../stairs-benchmark/benchmark.py) 只在单独的 8 级直梯上以固定速度行走，不计入 Urban Stairs。闭环跟踪则在预热 0.7 秒后每 20 ms 更新一次。两种入口均检查越过末级、足端位置、姿态及停稳，跟踪另检查终点水平误差。按方向查看 `summary.json` 的 `success`、`checks` 和 `end`。四足承重保留在 `diagnostics`，不参与判定。对应的 `trajectory.npz` 保存运动记录；跟踪另存参考点、控制时钟和冻结状态。

```bash
python ../Stair-Height-Planner/isaac.py compare \
  --plan /data/runs/s02-tracking/plans/up/plan.json \
  --poses /data/runs/s02-tracking/up/trajectory.npz
```

以下回放工具针对自检直梯，不还原 Urban 场景。运行记录默认不含视频。使用 Rerun 时在服务器激活环境并保持服务运行：

```bash
uv pip install -r requirements-viewer.txt
bash viewer.sh
```

在本机建立隧道，将 `gpu-host` 换成自己的 SSH 别名。保持端口仅监听回环地址。

```bash
ssh -NT -o ExitOnForwardFailure=yes \
  -L 127.0.0.1:9090:127.0.0.1:9090 -L 127.0.0.1:9876:127.0.0.1:9876 gpu-host
```

在服务器另一终端激活相同环境，按需运行：

```bash
python benchmark.py --live --out /data/runs/live-003
python viewer.py /data/runs/straight-001/up
python viewer.py /data/runs/straight-001/down
python viewer.py /data/runs/straight-001/up --rrd /data/runs/up.rrd
MUJOCO_GL=egl python render.py /data/runs/straight-001/up --out /data/runs/straight-001/up.mp4
```

打开 [Rerun Web Viewer](http://127.0.0.1:9090/?url=rerun%2Bhttp%3A%2F%2F127.0.0.1%3A9876%2Fproxy)，在 Recordings 中选方向，沿 `sim_time` 回放。服务只临时缓存数据，释放实例前备份轨迹和清单。

</details>
