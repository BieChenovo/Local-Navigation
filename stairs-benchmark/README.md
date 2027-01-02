# Urban Stairs v1 · 楼梯通行基准

Urban Stairs v1 收录 **8 类、32 个三维楼梯场景**，用于比较机器人在不同楼梯上的上行和下行表现。每个场景都提供几何一致的 USD 和 OBJ 模型，以及两个方向的候选起点。USD 模型包含静态碰撞网格。

[场景清单](urban/assets/catalog.json) · [模型文件](urban/assets/) · [离线图录](urban/assets/index.html) · [Rerun 三维预览](urban/assets/urban-v1.rrd) · [资产校验与复现](#资产校验与复现)

## XYZ 与 SCAN 闭环对照

[评测入口](compare_navigation.py) 负责对照、导出和启动仿真。[Urban 适配器](urban_planning.py) 读取场景并构造高程图，[SCAN 适配器](scan_baseline.py) 调用对照规划器。两个规划器共用 [XYZ 控制器](../XYZ-Planner/controller/) 和 [策略输入转换](../XYZ-Planner/interfaces/isaac.py)。在本目录执行 `python -B -m unittest test_rolling test_xyz test_scan_tracking test_benchmark` 可检查 CPU 规划和跟踪。

[实验入口和评分规则](../XYZ-Planner/README.md)使用资产原始坐标、同一策略和跟踪器。默认按[场景清单](urban/assets/catalog.json)逐一评测全部场景的上行与下行。多起点场景取每个方向的第一个候选点。可用 `--scenes L02 U02` 选择子集。连续滚动规划使用 `--planner xyz-rolling`。独立的 `benchmark.py` 保留无规划器的直梯测试。

## 场景图鉴

[直梯](#s-直梯) · [直角梯](#l-直角梯) · [折返梯](#u-折返梯) · [螺旋梯与弧梯](#c-螺旋梯与弧梯) · [公共空间](#p-公共空间) · [坡道与台阶](#r-坡道与台阶) · [固定障碍](#o-固定障碍) · [不规则踏步](#i-不规则踏步)

点击图片查看原图。各图独立缩放，**青绿色**表示连续坡面，**橙红色**表示纸箱、行李等固定障碍。尺寸为设计值。模型参考了 [26 项实景与案例资料](urban/sources.json)，不复刻具体建筑。

### S 直梯

| S01 · 住宅窄直梯 | S02 · 公共楼宽直梯 |
| :---: | :---: |
| [![S01 住宅 · 窄直梯](previews/S01.webp)](previews/S01.webp) | [![S02 公共楼 · 宽直梯](previews/S02.webp)](previews/S02.webp) |
| 16 级 · 宽 1.16 m · 级高 175 mm | 18 级 · 宽 2.20 m · 级高 150 mm |

### L 直角梯

| L01 · 住宅转角 | L02 · 医院转角 | L03 · 住宅扇步 | L04 · 展厅圆角 |
| :---: | :---: | :---: | :---: |
| [![L01 住宅 · 紧凑直角平台](previews/L01.webp)](previews/L01.webp) | [![L02 医院 · 深平台与加宽出口](previews/L02.webp)](previews/L02.webp) | [![L03 住宅 · 三扇步转角](previews/L03.webp)](previews/L03.webp) | [![L04 展厅 · 六扇步圆角](previews/L04.webp)](previews/L04.webp) |
| 紧凑平台 | 深平台、宽出口 | 3 级扇形踏步 | 6 级扇形踏步 |

### U 折返梯

| U01 · 公寓折返 | U02 · 病房楼折返 | U03 · 住宅折返 | U04 · 庭院三段梯 |
| :---: | :---: | :---: | :---: |
| [![U01 公寓 · 紧凑折返梯](previews/U01.webp)](previews/U01.webp) | [![U02 病房楼 · 纵深平台大梯井](previews/U02.webp)](previews/U02.webp) | [![U03 住宅 · 连续六扇步折返](previews/U03.webp)](previews/U03.webp) | [![U04 庭院 · 两次直角转弯](previews/U04.webp)](previews/U04.webp) |
| 平台深 1.30 m | 平台深 2.70 m | 连续 6 级扇步 | 两次直角转弯 |

### C 螺旋梯与弧梯

| C01 · 阁楼中柱梯 | C02 · 塔楼螺旋梯 | C03 · 商场弧梯 | C04 · 中庭环梯 |
| :---: | :---: | :---: | :---: |
| [![C01 阁楼 · 中柱悬挑整圈](previews/C01.webp)](previews/C01.webp) | [![C02 塔楼 · 超一圈螺旋梯](previews/C02.webp)](previews/C02.webp) | [![C03 商场 · 大半径弧梯](previews/C03.webp)](previews/C03.webp) | [![C04 中庭 · 半圆环梯](previews/C04.webp)](previews/C04.webp) |
| 360° · 17 级 | 480° · 25 级 | 120° · 22 级 | 180° · 25 级 |

### P 公共空间

| P01 · 换乘站 | P02 · 站厅 | P03 · 博物馆 | P04 · 学校看台 |
| :---: | :---: | :---: | :---: |
| [![P01 换乘站 · 双梯段直通平台](previews/P01.webp)](previews/P01.webp) | [![P02 站厅 · 三段两处休息平台](previews/P02.webp)](previews/P02.webp) | [![P03 博物馆 · 对称双出口](previews/P03.webp)](previews/P03.webp) | [![P04 学校 · 中间通道与双侧看台](previews/P04.webp)](previews/P04.webp) |
| 两段各 13 级 | 三段各 10 级 | 对称双出口 | 中间通道、两侧看台 |

### R 坡道与台阶

| R01 · 地铁 | R02 · 地下通道 | R03 · 车站 | R04 · 广场 | R05 · 通道 |
| :---: | :---: | :---: | :---: | :---: |
| [![R01 地铁 · 两侧台阶夹中央推行坡](previews/R01.webp)](previews/R01.webp) | [![R02 地下通道 · 单侧窄推车槽](previews/R02.webp)](previews/R02.webp) | [![R03 车站 · 双侧连续坡带](previews/R03.webp)](previews/R03.webp) | [![R04 广场 · 斜穿阶梯的坡道](previews/R04.webp)](previews/R04.webp) | [![R05 通道 · 台阶接缓坡再接台阶](previews/R05.webp)](previews/R05.webp) |
| 中央推行坡 | 单侧推车槽 | 双侧坡带 | 坡道斜穿台阶 | 中段缓坡 |

### O 固定障碍

| O01 · 住宅 | O02 · 公共楼 | O03 · 公寓 | O04 · 医院 | O05 · 车站 |
| :---: | :---: | :---: | :---: | :---: |
| [![O01 住宅 · 错侧堆放纸箱](previews/O01.webp)](previews/O01.webp) | [![O02 公共楼 · 行李占用中线](previews/O02.webp)](previews/O02.webp) | [![O03 公寓 · 平台鞋柜缩窄转弯区](previews/O03.webp)](previews/O03.webp) | [![O04 医院 · 平台花盆与转角盲区](previews/O04.webp)](previews/O04.webp) | [![O05 车站 · 双排中间扶手分流](previews/O05.webp)](previews/O05.webp) |
| 纸箱左右交错 | 行李占据中线 | 平台鞋柜 | 转角花盆 | 双排扶手分流 |

### I 不规则踏步

| I01 · 旧楼单级抬高 | I02 · 旧巷不等高 | I03 · 庭院不等深石阶 | I04 · 山巷偏移踏步 |
| :---: | :---: | :---: | :---: |
| [![I01 旧楼 · 单级抬高后补偿](previews/I01.webp)](previews/I01.webp) | [![I02 旧巷 · 连续不等高](previews/I02.webp)](previews/I02.webp) | [![I03 山地 · 不等深庭院石阶](previews/I03.webp)](previews/I03.webp) | [![I04 山巷 · 渐窄偏移踏步](previews/I04.webp)](previews/I04.webp) |
| 第 6 级高 211 mm | 级高 119–180 mm | 踏深 270–490 mm | 宽度从 1.86 减至 1.04 m |

## 如何选取对照场景

| 想比较的问题 | 建议场景 | 保持不变的条件 |
| --- | --- | --- |
| 窄梯上出现纸箱或单级高度突变时，机器人还能通过吗？ | S01 → O01 / I01 | 16 级、宽 1.16 m、总抬升 2.80 m |
| 中线有行李和多级高度变化分别有什么影响？ | S02 → O02 / I02 | 18 级、宽 2.20 m、总抬升 2.70 m |
| 折返平台上的鞋柜会影响转身吗？ | U01 → O03 | 两段各 9 级、平台深 1.30 m |
| 直角平台上的花盆会影响转弯吗？ | L02 → O04 | 11 + 12 级、平台深 2.90 m |

## 使用场景集

- **模型**：按 [场景清单](urban/assets/catalog.json) 的 `id` 查找 `usd` 或 `obj`，路径相对 [urban/assets/](urban/assets/)。单位为米，右手系，Z 轴向上，下平台为 Z = 0。保留三角网格碰撞，单一高度图无法表达 C02 重叠的梯段。
- **起点**：`up` 和 `down` 分别是上、下行候选起点，不是预设路线。`surface_xyz` 为地面坐标，需另加机器人站立高度；`yaw_deg` 从 +X 绕 +Z 逆时针计量。R01 可选左侧台阶、中央坡道或右侧台阶。
- **对照**：v1 只固定几何和候选起点。比较时请记录版本、方向、起点编号、终点区域和成功判据，分别报告上行与下行结果。

用浏览器打开 [离线图录](urban/assets/index.html) 可按类别筛选。用 Rerun 打开 [三维预览](urban/assets/urban-v1.rrd)，沿 `scene_index` 切换 1–32 号场景。起点标记为便于查看上移了 9 cm，实际坐标以清单为准。

### Go2 闭环回放的到达判定

本仓库的 Go2 跟踪实验只给出一个 `success`。在目标平台完成 2 秒保持，且满足以下条件才算到达：

- 末帧机身水平误差小于跟踪器的 `finish_dist`（默认 15 cm），机身离目标平台的高度与 40 cm 相差小于 20 cm。
- 最后 1 秒（50 帧）内，每只脚距目标点的水平距离均小于 75 cm，足端高度与平台相差均小于 12 cm。
- 同一秒内机身倾角始终小于 25°，水平位置在 X、Y 两轴的极差组成的向量长度小于 20 cm。

`summary.json` 的 `checks` 只含上述七项判据。末秒四足竖直力峰值与每只脚是否都曾超过 2 N 记录在 `diagnostics`，不参与判定；逐帧接触力保留在 `trajectory.npz`。历史回放需用同一规则重算，不混用旧的承重判定。端到端统计仍包含规划拒绝，执行超时不算到达。

## 资产校验与复现

模型已随仓库提供，无需 GPU 或重新建模。从仓库根目录运行：

```bash
cd stairs-benchmark/urban
sha256sum -c SHA256SUMS    # macOS：shasum -a 256 -c SHA256SUMS
```

<details>
<summary>重新生成场景与图录</summary>

[场景参数](urban/cases.json) 中的 `refs` 对应[参考来源](urban/sources.json)。[几何生成器](urban/geometry.py) 定义踏步、平台、障碍和起点。清单中 `flights` 按单条路线计级，含扇步，不含坡道；`height_m` 包含坡段抬升。USD 静态碰撞网格位于 `/Stairs/Surface`。

已验证的生成环境：Python 3.12、manifold3d 3.3.2、NumPy 2.5.5、trimesh 5.2.6、rtree 1.4.1、rerun-sdk 0.29.2 和 OpenUSD（`pxr`）。生成图录另需 Open3D 0.20.0 和 Pillow 13.0.0。

在 `stairs-benchmark/urban/` 下使用新目录，保留 v1 原始资产：

```bash
python export.py --out build-new
rerun rrd verify build-new/urban-v1.rrd
python gallery.py build-new
```

[几何校验](urban/validate.py) 检查闭合性、连通性、表面高度及螺旋梯净空，不判定机器人能否通过。

</details>
