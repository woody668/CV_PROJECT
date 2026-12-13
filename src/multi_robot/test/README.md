# multi_robot 测试与验收程序

本目录包含前沿/分配栅格检查、Garage 绕障仿真及团队状态验收程序。仿真类检查会启动 Gazebo 并占用 CPU，执行前先核对对应实验场景和资源预算。

`garage_detour.py` 通过项目 WebSocket 发送 `navigate`，测量箱体净距、目标误差、队友位移和底盘执行反馈。默认依次控制双车，单车使用 `--single`。

`dynamic_obstacle.py` 在单车目标导航时令箱体进入路径并离开，记录点云、轨迹、速度及局部路径。通过 `scripts/run_garage_acceptance.sh 新输出目录 dynamic_nav` 运行。
