# Robot Autonomous Exploration

本仓库用于计算机视觉课程期末项目：复现并分析 TARE 单机器人自主探索系统。仓库集中保存通用安装说明、仿真教程、系统分析和课程项目脚本。两个上游参考仓库作为独立 checkout 使用，保持原始源码和 Git 历史。

## 文档导航

- [环境搭建](docs/环境搭建.md)：Ubuntu 20.04、ROS Noetic、依赖仓库和 Catkin 编译流程。
- [仿真操作教程](docs/仿真操作教程.md)：手动导航、自主探索、RViz、ROS 查询和场景切换。
- [系统架构](docs/系统架构.md)：节点职责、Topic 与点云到速度命令的链路。
- [源码导读](docs/源码导读.md)：核心包、类、函数和规划实现。
- [实机部署接口分析](docs/实机部署接口分析.md)：仿真与真实机器人之间的接口要求。
- [协作约定](docs/协作约定.md)：参考仓库、分支和大资源管理原则。

## 项目目录

建议将课程仓库与两个参考仓库放在同一个工作区：

~~~text
robot-exploration/
├── autonomous_exploration_development_environment/
├── tare_planner/
└── CV_PROJECT/
~~~

仿真脚本默认从用户主目录下的 projects/robot-exploration 读取两个参考仓库；如需其他布局，需同步调整脚本中的路径配置。

## 固定版本

| 仓库 | 分支 | 固定 commit |
|---|---|---|
| autonomous_exploration_development_environment | noetic | bf0cba71365271ebff09831a05afd78578150300 |
| tare_planner | melodic-noetic | 44500592b86138257273e0cab264e6a847ccefc7 |

依赖版本、下载方式和编译步骤见[环境搭建](docs/环境搭建.md)。

## 快速运行

在已完成环境安装并进入 Ubuntu 20.04 终端后：

~~~bash
~/projects/robot-exploration/CV_PROJECT/scripts/sim.sh start manual gui garage
~~~

运行自主探索：

~~~bash
~/projects/robot-exploration/CV_PROJECT/scripts/sim.sh restart explore gui garage
~~~

查看状态和停止：

~~~bash
~/projects/robot-exploration/CV_PROJECT/scripts/sim.sh status
~/projects/robot-exploration/CV_PROJECT/scripts/sim.sh stop
~~~

可用场景和其他操作见[仿真操作教程](docs/仿真操作教程.md)。