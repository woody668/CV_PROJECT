# Garage 单机器人 WebSocket 遥控

客户端通过 WebSocket 发送归一化摇杆指令。服务端把指令交给 `robot_control`，后者发布 `/joy`。ADEV 的 `localPlanner` 和 `pathFollower` 继续负责路径选择和速度输出。回包里的位姿和速度来自 `/state_estimation` 里程计。

## 启动与使用

在 ROS Noetic 的 Ubuntu 终端中安装依赖并构建课程仓库。

~~~bash
sudo apt install python3-websockets
cd ~/projects/robot-exploration/CV_PROJECT
source /opt/ros/noetic/setup.bash
catkin_make
~~~

在终端一启动 Garage 手动模式和遥控节点。需要在 Windows 桌面观察机器人时，将 `headless` 换成 `gui`。

~~~bash
cd ~/projects/robot-exploration/CV_PROJECT
bash scripts/sim.sh start manual headless garage
source devel/setup.bash
roslaunch websocket_control teleop.launch
~~~

在终端二查询状态，向前行驶一秒，再原地左转。每条运动命令到时后，客户端主动发出停车指令并释放控制权。按 Ctrl+C 可提前结束当前动作。方向参数还支持 `back`、`right`。

~~~bash
cd ~/projects/robot-exploration/CV_PROJECT
source devel/setup.bash
rosrun websocket_control teleop_client.py status
rosrun websocket_control teleop_client.py forward --level 0.35 --seconds 1
rosrun websocket_control teleop_client.py left --level 0.25 --seconds 1
rosrun websocket_control teleop_client.py status
~~~

结束后在终端一按 Ctrl+C 退出遥控节点，再执行 `bash scripts/sim.sh stop`。来源互斥目前覆盖 WebSocket 客户端。遥控期间使用单一运动输入源，避免同时操作实体手柄、RViz 目标点或 TARE。

## 接口

默认使用 `ws://127.0.0.1:8765`，配套命令行客户端在同一台电脑上运行。另一台电脑可通过 SSH 转发该端口。启动参数 `host`、`port`、`timeout` 分别配置监听地址、端口和输入超时秒数。该端口供本机和可信 SSH 通道使用。

每帧发送一个 JSON 对象，每条请求对应一个回包。空闲连接可以查询状态。运动操作需要在同一条连接上先取得控制权。

| 请求 | 行为 |
|---|---|
| `{"op":"status"}` | 查询当前连接的控制权和最新里程计 |
| `{"op":"acquire"}` | 请求控制权。已有其他操作者时返回 `busy` |
| `{"op":"drive","forward":0.35,"turn":0}` | 两个轴的取值范围为 −1 到 1。正值分别表示向前、向左，零前进量配合转向量可原地转向 |
| `{"op":"stop"}` | 输出零摇杆指令，停车过程受上游跟踪器减速度约束 |
| `{"op":"release"}` | 输出零摇杆指令并释放控制权 |

持续移动时客户端每 0.1 秒更新输入。默认连续 0.5 秒没有新的控制指令，服务端收回控制权。连接关闭也会触发停车。`robot_control` 另用单调时钟检查最后一次运动输入，桥接进程意外退出时也能归零。重新移动需要再次请求控制权。

回包字段 `ok` 表示请求是否被接受，`owner` 表示当前连接是否持有控制权，失败时附带 `error`。`odom` 在第一条里程计到达前为 `null`，之后包含坐标系、位置（米）、航向（弧度）、前进速度（米/秒）、偏航角速度（弧度/秒）、ROS 时间戳及最近一条消息的接收年龄 `age_s`。判断车辆是否已经停稳时，检查新的里程计速度。

## 验证

在已载入课程工作区的终端执行 `rostest websocket_control teleop.test`。测试使用隔离的 ROS master、本地 WebSocket 和构造的里程计消息，检查四个方向的摇杆输出、控制权竞争、停车、超时、断线及反馈字段。Garage 的运动验收可使用上面的命令观察 `x`、`y` 和 `yaw_rad` 的变化，并在停车后检查两个速度分量。
