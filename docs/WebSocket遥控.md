# Garage 手动接管与恢复探索

机器人有三个模式。启动时为待机 `standby`，操作者可以让 TARE 自主探索 `auto`，也可以取得手动控制权 `manual`。模式切换期间，Gazebo、定位和 TARE 始终运行，TARE 持续根据点云和机器人当前位置更新地图与路径。

## 同一次仿真中切换模式

首次使用时，在 ROS Noetic 的 Ubuntu 终端构建课程工作区。键盘窗口使用 Tk，简体中文文字使用 Noto CJK 字体。

~~~bash
sudo apt install python3-websockets python3-tk fonts-noto-cjk
cd ~/projects/robot-exploration/CV_PROJECT
source /opt/ros/noetic/setup.bash
catkin_make
~~~

终端一进入课程仓库，运行 `bash scripts/garage_control.sh headless`。脚本启动 Garage、局部规划、TARE 和遥控服务。想观察 Gazebo 和 TARE RViz 时，将 `headless` 换成 `gui`。每次运行一套 Garage。如果此前用 `sim.sh` 启动过仿真，先执行 `bash scripts/sim.sh stop`。

终端二查询模式，开始探索，然后打开手动接管窗口。

~~~bash
cd ~/projects/robot-exploration/CV_PROJECT
source devel/setup.bash
rosrun websocket_control teleop_client.py status
rosrun websocket_control teleop_client.py resume
rosrun websocket_control teleop_client.py takeover
~~~

1. 窗口显示“等待停车”时，控制器已经阻断 TARE 目标并输出零摇杆。收到连续更新的里程计，且平面速度和偏航角速度分别低于或等于 0.02 米/秒、0.02 弧度/秒至少 0.15 秒后，窗口显示“手动 · 本窗口控制”。
2. 让窗口保持焦点。按住 W/S 前进或后退，A/D 左转或右转。松开全部按键或移走焦点会归零摇杆，底盘按跟踪器的减速度停车。默认摇杆幅度为 0.35，启动窗口时可用 `--level` 调整。
3. 点击“恢复探索”，控制器等待 TARE 在该请求之后生成的新目标点，再让局部规划器跟踪它。点击“进入待机”可以让车停车。处于手动时关闭窗口、断开网络或超过输入超时，机器人都会回到待机。下一次自主行驶需要明确点击“恢复探索”或执行 `resume`。
4. 全部结束后在终端一按 Ctrl+C。仅关闭键盘窗口会结束这个客户端。自主模式由控制器保持，可从另一个终端执行 `rosrun websocket_control teleop_client.py standby` 停车。

无键盘窗口时也可用 `forward`、`back`、`left`、`right` 发送限时动作。例如 `rosrun websocket_control teleop_client.py left --seconds 1 --level 0.35` 会接管、转向、停车并释放控制权。原有的 `sim.sh start manual headless garage` 配合独立的 `roslaunch websocket_control teleop.launch` 可用于纯手动遥控。完整三态切换使用本页的联合启动脚本。

## WebSocket 接口

默认地址为 `ws://127.0.0.1:8765`。一帧发送一个 JSON 对象，连接收到对应的回包。`mode` 是机器人当前模式，`owner` 表示当前连接是否持有手动控制权。`odom` 包含里程计的时间戳、坐标系、位置、航向、线速度、角速度和接收年龄。首次收到里程计前该字段为 `null`。

| 请求 | 行为 |
|---|---|
| `{"op":"status"}` | 查询状态，可由旁观连接调用 |
| `{"op":"acquire"}` | 请求手动接管并等待停车确认。另一个连接占用时返回 `busy`，4 秒内无法确认停车则回到待机 |
| `{"op":"drive","forward":0.35,"turn":0}` | 手动控制者更新两个摇杆轴，范围 −1 到 1。正值分别表示向前、向左 |
| `{"op":"stop"}` | 当前控制者归零摇杆，手动控制权延续一个输入超时周期 |
| `{"op":"release"}` | 当前控制者停车并释放控制权 |
| `{"op":"standby"}` | 进入待机并停车。有手动控制者时只接受其请求 |
| `{"op":"resume"}` | 在联合启动模式中恢复 TARE。等待新目标最长 5 秒，超时保留待机并返回 `no_fresh_tare_waypoint` |

手动输入默认超时为 0.5 秒。查询状态不会续期。连接由 WebSocket 服务标识，控制权、超时和模式转换统一由 `robot_control/command` 管理。错误回包包含 `ok=false`、错误原因和当前模式。默认监听本机，远程命令行可用 SSH 端口转发接入。

## 观察与验证

联合启动将 TARE 的原始目标送到 `/tare_waypoint`。自主模式下，控制器才将目标转发到局部规划器的 `/selected_waypoint`。手动模式和待机模式下，局部规划器从 `/robot_control/joy` 接受控制器输入。`/cmd_vel` 始终由原始路径跟踪节点发布。

验收时，先记录 `status` 中的速度、位置和航向，再接管并转向。断开遥控后查询待机状态和静止位姿。显式恢复后，检查 `/sensor_coverage_planner/local_path` 的时间戳、`/selected_waypoint` 的新目标和里程计位移，三者可以共同判断车辆是否从接管后的位置继续探索。

构建后可运行 `rostest websocket_control teleop.test`，使用隔离的 ROS master 验证停车确认、来源互斥、断线、超时与新目标转发。
