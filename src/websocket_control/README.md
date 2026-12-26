# websocket_control

本包保留原有项目控制界面协议，并增加官方 Woosh 底盘客户端和 Gazebo 模拟端。项目控制 WebSocket 默认使用 8765 端口；Woosh 模拟端默认使用 8870 端口。两种 WebSocket 消息格式彼此独立：项目模式与控制权经 ROS 服务管理，不会写入厂商帧。

## 文件职责

- `scripts/websocket_server.py`：原有项目遥控 JSON 服务，调用 `robot_control/command`。
- `scripts/teleop_client.py`：状态查询、WASD 键盘接管、目标导航、恢复探索。
- `src/woosh_chassis/protocol.py`：官方 `woosh.robot.Twist`、`woosh.robot.PoseSpeed` 请求和 `woosh.Subscription` 订阅客户端。
- `src/woosh_chassis/simulator.py`：Gazebo 模拟服务端；限速指令交给 ROS 执行器，并等待里程计确认。
- `scripts/chassis_client.py`：把仲裁后的路径跟踪速度转换为官方帧、读取底盘反馈并向 Gazebo 执行器送速度。
- `scripts/chassis_sim.py`：只绑定回环地址的 Garage 模拟底盘，从仿真里程计生成反馈。
- `launch/controlled_vehicle.launch`：单车仿真、局部规划、控制权仲裁和双向底盘通信。
- `launch/garage_control.launch`：车辆、TARE 与项目遥控服务的联合启动入口。

## 安全和部署配置

速度取自 `/cmd_vel`，仅在 `robot_control` 宣告有效控制权租约时转发。待机、租约丢失、Twist 过期、断线和重连时输出零速；重连先发官方零速请求。默认仿真限速为 2 m/s 和 1.571 rad/s，属于仿真配置，不代表实机认证值。

单车实机联调使用 `real_robot.launch`；该入口不启动 Gazebo，且要求显式配置底盘地址、限速、车体尺寸和传感器偏移。12 月 25 日的[实机记录](../../实机记录/docs/09_实机探索结果.md)包含定位、点云及底盘里程。新场地和设备需重新核对外参与停车表现。仅在仿真启动文件中设置 `chassis_simulate:=false` 不会关闭 Gazebo。

## 验证

协议回环测试：

~~~bash
python3 src/websocket_control/test/test_chassis_protocol.py -v
~~~

Garage 仿真操作与协议字段见 `docs/WebSocket底盘通信.md`；官方原始资料见 `docs/websocket/`。
