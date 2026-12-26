# 实机数据索引

[项目首页](../../README.md) · [实机操作](../README.md) · [实验结果与分析](../docs/09_实机探索结果.md) · [归档清单](归档_20261225/README.md)

## 先看哪一轮

三组均为 2026-12-25 室内单车实验，上层机时间 UTC+8。看完整路线选 22:00；看走廊轮廓选 21:35；看转弯和长时间停留选 22:23。点击时间打开该轮全部文件。

| 启动时间 | 定位帧数 | 4 cm 点云 | 图片 | 可计算数据 |
|---|---:|---:|---|---|
| [22:00:35](trial_20261225_220035_737117/) | 1,220 | 569,355 | [俯视图](trial_20261225_220035_737117/preview.png) · [高处切片](trial_20261225_220035_737117/upper_slice.png) | [轨迹](trial_20261225_220035_737117/trajectory_map.csv) · [点云](trial_20261225_220035_737117/cloud_map_4cm.ply) · [NPZ](trial_20261225_220035_737117/map_4cm.npz) |
| [21:35:40](trial_20261225_213540_372709/) | 1,222 | 377,851 | [俯视图](trial_20261225_213540_372709/preview.png) · [高处切片](trial_20261225_213540_372709/upper_slice.png) | [轨迹](trial_20261225_213540_372709/trajectory_map.csv) · [点云](trial_20261225_213540_372709/cloud_map_4cm.ply) · [NPZ](trial_20261225_213540_372709/map_4cm.npz) |
| [22:23:39](trial_20261225_222339_615344/) | 1,927 | 484,945 | [俯视图](trial_20261225_222339_615344/preview.png) · [高处切片](trial_20261225_222339_615344/upper_slice.png) | [轨迹](trial_20261225_222339_615344/trajectory_map.csv) · [点云](trial_20261225_222339_615344/cloud_map_4cm.ply) · [NPZ](trial_20261225_222339_615344/map_4cm.npz) |

![22:00:35 走廊实测：青色为点云，橙色为定位轨迹，起点在左侧](trial_20261225_220035_737117/preview.png)

每次启动都重新建立局部 `map`。同一轮点云与轨迹可直接叠加；跨轮拼图需另做配准。橙线为 `sensor` 参考点轨迹，可能与车体中心有偏移。

## 离线使用

- 展示：`preview.png` 显示局部俯视图，`upper_slice.png` 仅显示地图 Z 在 0.25–1.00 m 的点。切片能突出墙面，留白可能来自遮挡或高度筛选。
- 三维查看：在 CloudCompare 中打开 `cloud_map_4cm.ply`，导入同目录 `trajectory_map.csv`，将 `x_m,y_m,z_m` 指定为 XYZ，坐标单位米。不要再对点云应用轨迹变换。
- 统计：`motion.json` 包含底盘反馈、模式和局部路径点数；`timeline.csv` 包含里程计与模式；`metadata.json` 为录制元信息，`summary.json` 为话题与运动统计。每组都有 `数据说明.txt`。
- 来源：前两组保留原始 `result.json`。22:23 归档时写满磁盘，结果、时间线和汇总按可读消息重建；结果文件单列为 `result_reconstructed.json`，无法确认的停车反馈与终止原因留空。

在仓库根目录用 Python 和 NumPy 读取主样本：

```python
from pathlib import Path
import numpy as np

folder = Path("实机记录/records/trial_20261225_220035_737117")
with np.load(folder / "map_4cm.npz") as d:
    poses = d["pose_xyz_xyzw"]       # 每行位置 xyz、四元数 xyzw
    xyz = d["points_xyz"]            # 体素代表点，已在 map 下
    times = d["scan_times_ns"][:, 0] # 消息头时间；第 2 列为录入时间
    first_seen = (times[d["scan_index"]] - times[0]) / 1e9
    print(poses.shape, xyz.shape, first_seen.max())
```

`scan_index` 指每个体素首次保留点的帧序号，`voxel_hits` 是该格累计点数。按首次观测时间可展示地图逐步形成的过程。逐帧原始扫描和 IMU 仍需[上层机原始录包](归档_20261225/robot_exploration_records.md)。

## 全部记录

- 12 月 20 日：[MID-360 静态采样](MID360_静态_20261220_150848/) · [FAST-LIO 静态定位](FASTLIO_静态_20261220_1517/采集说明.md) · [四轮规划预览](规划_20261220/)。
- 12 月 24 日：[碰撞逐帧复核](碰撞复盘_20261224_202746/逐帧核对.csv) · [时序图](碰撞复盘_20261224_202746/碰撞时序.png)。原包已清理，片段和图保留。
- 12 月 25 日：[Garage 仿真回归](仿真回归_20261225/README.md) · [42 轮筛选表](trial_screen_20261225.csv) · [补充采样及其他轮次统计](归档_20261225/README.md)。

离线复核：在仓库根目录执行 `python -B 实机记录/scripts/verify_records.py`。无需连接机器人。
