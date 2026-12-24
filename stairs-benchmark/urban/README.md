# Urban Stairs v1 | Go2 楼梯评测场景集

首个正式版本固定为 8 类、32 个场景。这里提供可重新生成的静态地形，不包含机器人实验结果。26 项图片参考见 [references.md](references.md)；参考结构，不标称实测尺寸，不构成建筑设计依据。几何以接触和通行空间为主，不模拟具体建筑装饰、摩擦差异或会移动的物件。

## 恢复固定场景集

从 Local-Navigation 仓库检出本次实验选定的提交，从仓库根目录进入 `stairs-benchmark/urban/`。无需云盘、GPU、Git LFS 或重新生成模型，使用 Git 中的预生成资产即可。

~~~sh
# Linux；macOS 可用 shasum -a 256 -c SHA256SUMS
sha256sum -c SHA256SUMS
~~~

校验范围：场景参数、32 对 USD/OBJ、[场景清单](assets/catalog.json)、离线图录和 Rerun 预览。以清单中的 `id` 作为场景标识，文件路径相对 `assets/`。对比实验请记录 Git 提交、场景 ID、方向和所用起点编号。不要用重新导出的文件覆盖本版资产；几何或起点变更应另建版本。

本版只定义场景与候选起点。机器人权重、控制器、规划器、轨迹及通过率均不在场景包内，父目录的直梯评分不适用于这些多路径场景。

## 看模型

- 用浏览器打开 assets/index.html。缩略图由导出的 USD 网格计算，已嵌入 HTML；仅点外部参考时需联网。
- 将 [urban-v1.rrd](assets/urban-v1.rrd) 拖入 Rerun 0.29.2，选择 `Go2-urban-v1` / Urban stairs | geometry, not episodes，在 scene_index 从 1 切到 32。青色 UP 和紫色 DOWN 标记起点，绿色为坡面，橙红为障碍。标记为方便观察上抬 9 cm，应取清单中的地面坐标。
- 推荐对照 03/05 (L01 平台 vs L03 三扇步)、07/09 (U01 平台 vs U03 六扇步)、12 (C02 480° 螺旋)、19 (R01 双梯夹坡)、22 (R04 斜穿坡道)、01/24/29 (S01 常规、O01 错侧障碍、I01 局部级高差)。

## 导入与实验设计

assets/catalog.json 为清单，按 id 关联 cases.json。采用米、右手系、Z 向上，XY 以整体包围盒中心为原点，下平台 z=0，底部 z=-0.20。USD 默认根 /Stairs，/Stairs/Surface 带静态三角碰撞和面颜色；OBJ 为相同三角形。引入 Isaac 场景时请保持单位和朝向，避免转为单个凸包或高度图（会填平级差或覆盖螺旋梯下层）。障碍属于固定碰撞体，不能被推走。

up、down 是两个方向的备选起点列表；surface_xyz 为地面点，yaw_deg 从 +X 绕 +Z 逆时针，另加机器人站立高度并随场景变换。它们不是控制路线。flights 为沿一条阶梯路径各段级数（含扇步；分叉不重复计；连续坡段不计级数），height_m 含坡段升高。rise/tread 为名义值，不代表每级或扇步各处深度。S01、S02 为无干扰对照；L、U 为转角，C 为曲线，P 为公共空间，R 为坡阶混合，O 为障碍，I 为不规则。除 S01/O01/I01 外，可比较 S02/O02/I02、U01/O03、L02/O04。比较规划器时应保持起终点和策略一致，分开记录上楼和下楼。

## 修改与复现

在独立 Python 环境下，修改 cases.json 的参数，特殊形状及采样点在 geometry.py。实测 Python 3.12、manifold3d 3.3.2、numpy 2.5.5、trimesh 5.2.6、rtree 1.4.1、rerun-sdk 0.29.2、OpenUSD 的 pxr（此机由 usd-exchange 提供）。生成图录另需 open3d 0.20.0 和 Pillow 13.0.0。预生成文件无需这些 Python 依赖。

    python export.py --out build-new
    rerun rrd verify build-new/urban-v1.rrd
    python gallery.py build-new

使用新输出目录，避免旧缩略图缓存。原 AutoDL 环境须先加载工程环境，并将资产工作目录下的 lib 加到 PYTHONPATH；该机 gallery.py 使用 LD_PRELOAD=/usr/lib/x86_64-linux-gnu/libstdc++.so.6 解决 C++ 库兼容。新增类型还应检查 gallery.py、atlas.html 的分类、来源及图例。

validate.py 对源网格、读回的 OBJ 和 USD 检查闭合、方向、单连通体、重复或退化面、总高和局部表面高度（误差限 0.1 mm），螺旋梯还采样检查重叠处净空。清单附每个文件的 SHA-256 及检测结果。几何校验不替代 PhysX 碰撞、Go2 上下楼或 SCAN 实验。
