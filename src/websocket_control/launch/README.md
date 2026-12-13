# WebSocket 启动文件

- `garage_control.launch`：组合 Garage 仿真、TARE 和控制权仲裁。
- `teleop.launch`：配置 WebSocket 服务、端口、命名空间及手柄输入。

双车端口由 `multi_robot/launch/robot.launch` 分别配置。

- `real_robot.launch`：单车实机联调入口，默认待机、不启动 Gazebo。需要真实定位、配准点云、TF 和经确认的底盘参数。
