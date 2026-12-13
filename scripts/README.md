# 项目脚本

- `record_real.py`：只读记录单车 ROS 话题，生成 rosbag、里程计与控制模式时间表。详见 [实机数据记录](../docs/实机数据记录.md)。

- `sim.sh`：单车 Garage/其他上游场景的启动、停止、重启和状态查看；支持指定初始 x/y。
- `garage_control.sh`：启动支持手动接管和恢复探索的 Garage 控制入口。
- `team_garage.sh`：启动双车 `nearest` 或 `cooperative` 场景，可选 GUI/headless、起点和局部规划速度；默认速度保持原有 1.0 m/s。
- `run_garage_baseline.sh`：运行原始 TARE 单车基线。
- `run_m4_experiments.sh`：运行 M4 三组配对评价；实验前需确认场景、轮数和仿真时长。

- `build_garage_lidar.sh` 在课程工作区构建雷达退出修复。首次跑 M4 前执行一次。[补丁说明](patches/README.md)
- `run_garage_acceptance.sh` 在四个独立 Garage 世界验收单车与双车目标导航、通信故障停车、重连和队友接手。第一个参数指定新输出目录。

脚本通过 `HOME` 定位 Linux 工作区，不保存本机账户或 Windows 磁盘路径。详细参数见各脚本帮助和 `docs/评价方案.md`。

动态障碍验收使用 `run_garage_acceptance.sh 新输出目录 dynamic_nav`，场景与结果见 [动态障碍记录](../docs/evidence/garage_dynamic_obstacle/README.md)。
