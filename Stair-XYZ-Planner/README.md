# Stair XYZ Planner · 楼梯三维样条规划

从 Urban Stairs 的 OBJ 和两个平台端点自动找路，在同一次求解中更新三次 B 样条的 X、Y、Z 控制点。楼梯转角和绕行点由地图计算。对照组使用同一引导路线上的 SCAN C++ 局部规划器。两组共用仓库内的 SCAN 闭环跟踪器和 Isaac Lab 运动策略，仿真只接收机体系平面速度及偏航角速度。

## 直接对照

在 Local-Navigation 根目录执行。已有 [stairs-benchmark](../stairs-benchmark/) 仿真环境时，把下方的 /data/go2-runtime 换成实际安装位置。环境需要 C++14 和 Eigen 3。已安装系统 libeigen3-dev 时可直接用，也可以设置 EIGEN_INCLUDE 指向含 Eigen/Core 的目录，或在虚拟环境中安装 cmeel-eigen。

```bash
source stairs-benchmark/env.sh /data/go2-runtime
python Stair-XYZ-Planner/compare.py --simulate --out stairs-benchmark/runs/xyz-v1
```

默认按[场景清单](../stairs-benchmark/urban/assets/catalog.json)顺序处理所有场景，种子为 42。Urban Stairs v1 共 32 个场景，每个场景有上下行两个方向、两个规划器，共 128 个规划请求。每个方向使用该方向的第一个候选起点，终点取反方向的第一个候选点。P03、R01、R04 的其他候选点不计入本轮。

每条能进入仿真的轨迹会启动一个独立的 Isaac Lab 进程。目录须为新路径。只看转角可加 `--scenes L02 U02`，只跑某一座的上行可加 `--scenes L02 --planner xyz --direction up`。

首次安装使用 Linux x86_64、Python 3.12、Git LFS 和支持 CUDA 12.8 的 NVIDIA 环境。仅在尚无运行环境时执行 `bash stairs-benchmark/install.sh /data/go2-runtime`，安装目录需为空且尚未创建。该脚本固定 go2_rl_lab、Newton 和 mixed 82.5k 权重。它不安装系统编译工具和 Eigen。

### 无 GPU 的离线检查

Python 3.9+、NumPy、SciPy、C++14、Eigen 3 即可准备轨迹，单元测试还需要 trimesh。默认只生成轨迹。下面的命令均不启动物理仿真。

```bash
python Stair-XYZ-Planner/compare.py --prepare-only --out stairs-benchmark/runs/xyz-cpu
(cd Stair-XYZ-Planner && python -B -m unittest -v test_xyz)
```

## 查看结果

- `comparison.json` 给出每组请求、规划、几何检查、完成仿真与成功次数。成对结果只计入两个规划器都完成物理评估的同一场景、方向和种子。未进入仿真的失败保留在请求总数。
- `summary.csv` 逐行区分 planning、reference_pass、simulation、success。success 空白表示没有物理结果。规划拒绝、环境错误、物理失败分别记录。plan_s 是准备单个候选的耗时，含导出和子进程开销，不含公共 A* 与编译。
- 例如 `U02/up/guide.csv` 是公共引导线。`U02/up/xyz/` 和 `U02/up/scan/` 保存 result.json。解出的轨迹另存为 plan.json 和 reference.csv。SCAN 子目标、每次重试和日志也保留在对应目录。
- 完成仿真后查看 `rollout/summary.json` 与 `rollout/trajectory.npz`。后者包含实际位姿、足端、接触力、命令、参考 XYZ、跟踪器时钟及转向冻结标志。上行与下行均按资产中的起点、朝向和终点比较。[到达判定](../stairs-benchmark/README.md#go2-闭环回放的到达判定)检查目标水平误差、楼层、保持两秒、末秒足端位置、倾角与位移。终点不要求固定航向，四足承重仅作诊断。

### 评分约定

planning 为 ok 表示有可用于仿真的候选。缺少可达支撑、侧向包络越界、求解器未收敛、速度或加速度超限、拼接位置跳变超过 10 cm 时不运行。两组都将高度偏差、坡度和竖向净空超限记入 flags 并令 reference_pass 为假，允许在隔离仿真中观察策略是否还能通过。不可将这些候选用于真机。XYZ 的优化目标与几何检查相关，不能单用 reference_pass 判断算法优劣。优先比较完整请求集和配对仿真成功率，并结合实际轨迹、耗时、转向冻结和误差解释。

## 实现与比较边界

1. [terrain.py](terrain.py) 将单层 OBJ 栅格化到 2.5 cm。对超过 20 cm 的相邻高差切断连接，从起点提取可达支撑面。双圆柱半径 25 cm，前后偏移 18 cm。A* 避开断边与缺失区域，在台阶上惩罚横切，自动构造公共路线。没有读取模型颜色、物体类别或中间途经点提示。
2. [planner.py](planner.py) 在约 18 cm 间隔采样引导线。首尾各三个控制点固定，其余控制点的三个分量都交给 L-BFGS-B。每次迭代重新查询当前 XY 对应的高度、净空和侧向距离。高度残差为 `z − H(x,y) − 0.40`，导数包含水平地形梯度。代价还包括平滑、偏离引导线、速度、加速度、坡度与碰撞。转向会改变双圆柱的位置，求导时包含这项变化。
3. [baseline.py](baseline.py) 从同一 A* 路径按弦误差和高度变化划出局部目标，间隔至多约 2.75 m，在 5 cm 静态体素图上实际调用仓库 [reboundReplan](../SCAN-Planner/src/planner/plan_manage/src/planner_manager.cpp)。中间目标考虑前后净空。首次拒绝时允许提高 5 cm 的中间参考高度并重新分段一次，起终点不变。两次都拒绝则记录失败。SCAN 使用自身的线性 Z 初始化、避障、优化和时间重分配。该对照是共享地形引导的分段 SCAN，不包含 ROS FSM、实时滚动重规划、定位漂移或真机执行器。各段可能有小幅接缝，速度和加速度的段内界限不保证接缝连续。
4. 两组均在求解后按导数控制点统一放慢过快的样条段，水平速度上界 0.48 m/s，三维加速度上界 0.75 m/s²。XYZ 联合优化在求解时保持节点时间不变。两组时间长度可以不同。仿真以 50 Hz 经过同一个 [trackStep](../SCAN-Planner/src/planner/plan_manage/include/plan_manage/closed_loop_tracking.h)，跨 SCAN 子段持续前视，保持同一航向锁存状态。Z 不直接作为速度命令。
5. 当前假设平滑地形上方 40 ± 8 cm、最大坡度 30°、前后包络中心竖向净空 16 cm。优化时对平滑包络额外预留 2.6 cm，侧向目标余量 5 cm。密集采样按未平滑的栅格复查。参数是实验假设，几何检查不保证落足、稳定性或承载能力。

可选场景见 `python Stair-XYZ-Planner/compare.py --help`。L01、L03、U01、U03 等陡梯可能超出上述假设，I01 有超门限级差，O01 可能无足够宽的通道。重叠梯段超出当前单层高度图的表达能力。C02 也会进入评测，当前地图会将上下平台判为不连通。两个规划器共用该地图与引导线，因此两组都会记录 `disconnected_support` 并继续下一场景。这类记录表示公共地形处理失败，不能直接归因于样条优化器。
