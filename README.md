# 机器人自主探索｜TARE 单车实机与 Garage 双车协同

计算机视觉课程项目。单车以 MID-360 和 FAST-LIO 建图定位，用 TARE 选择探索目标、ADEV 生成并跟踪局部路径，通过 Woosh WebSocket 控制底盘。双车在 Garage 仿真中实现隔离、共享地图、前沿任务分配和故障接手。

## 结果与入口 · 2026-12-26

| 想看什么 | 从这里开始 |
|---|---|
| 实机效果 | [三轮实机对比](实机记录/docs/09_实机探索结果.md) · [点云、轨迹与逐轮数据](实机记录/records/README.md) · [42 轮筛选表](实机记录/records/trial_screen_20261225.csv) |
| 设备交接 | [两份上层机说明与归档清单](实机记录/records/归档_20261225/README.md) · [实机控制与参数](实机记录/docs/08_自主探索.md) |
| 传感器、碰撞与停车 | [实机记录](实机记录/README.md) · [历史碰撞及 Garage 回归](实机记录/records/仿真回归_20261225/README.md) |
| 仿真展示 | [长程数据与复现](docs/evidence/garage_full_20261226/README.md) · [点云动态回放](docs/evidence/garage_full_20261226/exploration.mp4) · [4K 轨迹](docs/evidence/garage_full_20261226/garage.png) |
| 历史仿真 | [双车 60 秒验收](docs/evidence/garage_team_20261226/README.md) · [旧版九轮结果](docs/evidence/M4结果分析.md) · [验收材料](docs/evidence/README.md) |
| 安装与操作 | [环境搭建](docs/环境搭建.md) · [单车仿真](docs/仿真操作教程.md) · [双车操作](docs/双车协同探索操作.md) · [全部文档](docs/README.md) |
| 阅读代码 | [系统架构](docs/系统架构.md) · [源码导读](docs/源码导读.md) · [脚本](scripts/README.md) · [协作约定](docs/协作约定.md) |

**实机主样本**：22:00:35 自主模式 120.02 秒，底盘平移约 98.26 秒，反馈里程约 22.44 米。下图青色为降采样点云，橙色为定位轨迹。实机只验证了单车，历史运行出现过碰撞和长时间停留。

![走廊实机轨迹与点云](实机记录/records/trial_20261225_220035_737117/preview.png)

**Garage 双车仿真**：两车从相邻位置出发，分别探索两侧车库，最后返回补扫。370.004 秒时，两车连续 5 秒没有可达任务，自动结束。总里程 977.20 米，观测体素并集 3491.15 m³。终图剩 6 个候选点，两车均无通路。结论限于本次单层地图。

[![双车实测轨迹与逐帧配准点云](docs/evidence/garage_full_20261226/preview.jpg)](docs/evidence/garage_full_20261226/exploration.mp4)

## 只看数据，无需机器人

本仓库保存 4 cm 点云、轨迹、模式时间线、底盘反馈与统计；三份原始 ROS 录包约 16.20 GiB，留在上层机。安装 NumPy 后，在仓库根目录运行：

```bash
python -B 实机记录/scripts/verify_records.py
```

## 项目布局

建议将三个仓库放在同一 Linux 工作区：

~~~text
robot-exploration/
├── autonomous_exploration_development_environment/
├── tare_planner/
└── CV_PROJECT/
    ├── docs/                 # 设计、安装、仿真验收
    ├── scripts/              # 构建、仿真、部署与记录
    ├── 实机记录/             # 操作、实机代码、离线数据和交接
    └── src/
        ├── exploration_evaluation/
        ├── multi_robot/
        ├── robot_control/
        └── websocket_control/
~~~

`multi_robot` 包提供 `garage.launch`（M1 双车隔离）和 `explore.launch`（双车协同探索）。团队仿真入口为 `scripts/team_garage.sh`。

M1 双车隔离启动、分车控制与验收步骤见[双车操作说明](docs/M1双车隔离操作.md)。

仿真管理脚本默认从用户主目录下的 projects/robot-exploration 读取两个参考仓库；如使用不同布局，需要相应调整脚本路径。

## 固定上游版本

| 仓库 | 分支 | 固定 commit |
|---|---|---|
| autonomous_exploration_development_environment | noetic | bf0cba71365271ebff09831a05afd78578150300 |
| tare_planner | melodic-noetic | 44500592b86138257273e0cab264e6a847ccefc7 |

## 构建

完成环境安装后，在本仓库根目录执行：

~~~bash
catkin_make
bash scripts/build_garage_lidar.sh
source devel/setup.bash
~~~

新增双车功能依赖 ROS Noetic、ADEV 及 RotorS 工作区，并用 OpenCV 和 NumPy 处理二维地图。环境安装、依赖和编译顺序见 docs/环境搭建.md。

## 快速运行仿真

~~~bash
scripts/sim.sh start manual gui garage
scripts/sim.sh status
scripts/sim.sh stop
~~~

自主探索评价节点的启动与结果格式见 docs/评价方案.md。在仓库根目录运行 `bash scripts/garage_control.sh headless` 可启动支持手动接管和恢复探索的 Garage 仿真，操作命令见[遥控教程](docs/WebSocket遥控.md)。

双车协同仿真：

~~~bash
bash scripts/team_garage.sh gui
~~~

将 `gui` 改为 `headless` 可在无图形界面下运行。运行 `bash scripts/run_m4_experiments.sh` 会自动记录一轮双车探索，最长 600 仿真秒。启动和数据说明见[双车协同探索操作](docs/双车协同探索操作.md)。
