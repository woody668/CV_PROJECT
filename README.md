# Robot Autonomous Exploration

本仓库用于计算机视觉课程期末项目：复现和分析 TARE 单机器人自主探索系统，并实现 Garage 双机器人隔离、共享地图、前沿任务分配和异常接手。单车与双车共用 Woosh 底盘客户端。M4 已完成三套起点的九轮 Garage 配对复测，并保存双车轨迹回放。上游参考仓库作为并列依赖保留原始源码，课程功能、集成代码和文档集中在本仓库。

## 文档

- [单车实机记录](实机记录/README.md)：现场配置、静态采集、碰撞复盘与控制流程。
- [摆头、提前停车及 0.3 / 0.5 rad/s 转向对比](实机记录/records/仿真回归_20261225/README.md)：历史数据复核和本机 Garage 回归。
- 环境搭建：docs/环境搭建.md
- 仿真操作：docs/仿真操作教程.md
- [单车实机接入准备与底盘通信](docs/WebSocket底盘通信.md#单车实机接入准备)
- [单车实机运行与数据记录](docs/实机数据记录.md)：部署位置、记录、查看与数据说明。
- [实机一次性联通检查、自主运行与自动记录](实机记录/docs/08_自主探索.md)：限时任务由上层机运行，记录留在车载磁盘。
- [底盘通信协议与实机验证清单](docs/WebSocket底盘通信.md)
- [WebSocket 遥控](docs/WebSocket遥控.md)：Garage 中的 WASD 手动接管、待机与自主探索切换。
- 自主探索评价：docs/评价方案.md（包含 Garage 基线批量运行命令）
- [系统架构与双层 WebSocket 接口](docs/系统架构.md)
- 源码导读：docs/源码导读.md
- 实机部署接口：docs/实机部署接口分析.md
- 协作约定：docs/协作约定.md
- 多机器人协同探索设计：docs/多机器人协同探索设计.md
- [Garage 动态障碍验收](docs/evidence/garage_dynamic_obstacle/README.md)
- [Garage 目标导航与完整故障验收](docs/evidence/garage_ws_acceptance/README.md)
- [M4 数据、配对分析与复测状态](docs/evidence/M4结果分析.md)
- M1 双车隔离操作：docs/M1双车隔离操作.md
- 双车共享地图、任务分配与接手演示见 [M2–M3 操作与验收](docs/双车协同探索操作.md)。
- M1–M3 验收与 M4 复测状态见[多机器人阶段记录](docs/多机器人协同探索设计.md)。

## 项目布局

建议将三个仓库放在同一 Linux 工作区：

~~~text
robot-exploration/
├── autonomous_exploration_development_environment/
├── tare_planner/
└── CV_PROJECT/
    └── src/
        ├── exploration_evaluation/
        ├── multi_robot/
        ├── robot_control/
        └── websocket_control/
~~~

`multi_robot` 包提供 `garage.launch`（M1 双车隔离）和 `explore.launch`（M2 最近可达任务分配 / M3 协同分配）。团队仿真入口为 `scripts/team_garage.sh`。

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
bash scripts/team_garage.sh cooperative headless
~~~

选择 `nearest` 可运行 M2 基线，选择 `gui` 可显示 Gazebo 和双车 RViz。双车演示、验收结果和配对评价见[双车协同探索操作](docs/双车协同探索操作.md)。
