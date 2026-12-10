# WebSocket 流程检查

此目录包含 ROS 测试描述和遥控协议检查代码，覆盖连接状态、模式切换、键盘输入与停车行为。执行测试需 ROS Noetic 和对应工作区已构建。

`garage_faults.py` 在本机 8970 端口转发测试车辆的 Woosh 请求，连接单车 8870 或一号车 8871。程序只在实际速度执行后注入传输故障，记录里程计停车距离和重连首条速度。通过 `scripts/run_garage_acceptance.sh` 运行。
