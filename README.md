# Robot Autonomous Exploration

计算机视觉课程期末项目，当前以复现和理解原始单机器人自主探索系统为主；不改动两个参考仓库算法，不实现 WebSocket 或多机器人功能。

## 项目内容

- **docs/系统架构.md**：节点、Topic、消息和端到端数据链路。
- **docs/源码导读.md**：目录结构、核心功能包与算法源码入口。
- **docs/仿真操作教程.md**：启停、RViz、手动控制、导航、探索、ROS 检查和场景切换。
- **docs/实机部署接口分析.md**：仿真和实机接口差异、后续 WebSocket 接入位置。
- **scripts/sim.sh**：仿真管理脚本。

## WSL 项目位置

项目都存放在 Ubuntu-20.04-Robot 的 Linux 文件系统：**~/projects/robot-exploration/**。三个并列目录为：

- **autonomous_exploration_development_environment/**
- **tare_planner/**
- **CV_PROJECT/**（课程仓库）

两个参考仓库保留原始 Git 历史、分支和 Catkin 编译结构：

| 仓库 | 分支 | commit |
|---|---|---|
| autonomous_exploration_development_environment | noetic | bf0cba71365271ebff09831a05afd78578150300 |
| tare_planner | melodic-noetic | 44500592b86138257273e0cab264e6a847ccefc7 |

本仓库当前仍有未提交变更；提交前请先检查文件差异并由用户确认。

## 快速开始

在 Ubuntu-20.04-Robot 的 Ubuntu 终端：

~~~bash
~/projects/robot-exploration/CV_PROJECT/scripts/sim.sh start manual gui garage
~~~

切换为自主探索：

~~~bash
~/projects/robot-exploration/CV_PROJECT/scripts/sim.sh restart explore gui garage
~~~

查看状态并停止：

~~~bash
~/projects/robot-exploration/CV_PROJECT/scripts/sim.sh status
~/projects/robot-exploration/CV_PROJECT/scripts/sim.sh stop
~~~

详细操作及验证范围见 [仿真操作教程](docs/仿真操作教程.md)。

## 当前验证

- sim.sh 语法检查通过；Garage GUI 手动模式和自主探索模式均实际启动成功。
- WSLg 显示 Gazebo、基础 RViz、TARE RViz；运行图中出现 Gazebo、vehicleSimulator、localPlanner、pathFollower、TARE planner。
- 已实查雷达、里程计、地形、路径、目标点和速度 Topic 类型；目标点导航曾到达约 x=4.97 m。
- 当前没有连接 PS3 手柄，实体摇杆输入未验证。headless Garage、Campus 手动场景及停止流程均已验证。