# WebSocket 底盘通信

## 1. 目标

课程控制层继续使用项目自己的模式和控制权接口，底盘速度统一经过官方 Woosh WebSocket 子集。Gazebo 中的模拟服务端与真实机器人服务端使用同一客户端入口，切换实机时只需要替换服务端地址并确认设备版本行为。

链路：

```text
TARE / 人工遥控
  -> robot_control 控制权仲裁
  -> ADEV localPlanner / pathFollower
  -> /cmd_vel
  -> chassis_client
  -> woosh.robot.Twist
  -> chassis_sim 或真实底盘服务端
  -> PoseSpeed / Gazebo 执行器
```

项目控制 WebSocket 默认端口 8765；官方协议模拟端口单车默认 8870，双车默认 8871 和 8872。两类协议保持独立。

## 2. 官方资料结论

归档位置：`docs/websocket/upstream/`。

已阅读并归档：

- `robot_http_api.docx`：ROBOT-API v1.1.1。HTTP 示例不能直接替代 WebSocket 帧定义。
- `Robot_Data_Dictionary.html`：Woosh 类型和字段定义。
- `example.py`：官方建连和关闭示例。
- `WooshWebSocketClient.py`：官方请求、订阅和 API 封装示例。
- `轮臂控制API.html`：官方轮臂 V1.4 ROS API 页面。

用户给出的教程入口地址返回 HTTP 404。通过官方站点目录找到并保存了轮臂 V1.4 API 页面。该页面描述 ROS `/cmd_vel`，不等同于 Woosh WebSocket 协议。

确认字段：

| 类型 | 字段 | 含义 |
|---|---|---|
| `woosh.robot.Twist` | `linear` | 线速度，m/s，正值向前 |
|  | `angular` | 角速度，rad/s，正值逆时针 |
|  | `linear_y` | 横向速度，m/s |
| `woosh.robot.PoseSpeed` | `robot_id` | uint32 机器人编号 |
|  | `twist` | 当前线速度和角速度 |
|  | `pose` | x、y、theta |
|  | `map_id` | 地图编号 |
|  | `mileage` | 累计里程，单位米 |
| `woosh.Subscription` | `body.sub` | 是否订阅 |
|  | `body.topics` | 订阅类型列表 |

官方示例使用 `type`、`sn`、`body` 和 `ok` 匹配请求与响应。实现使用单调递增序号、单连接在途请求锁和超时后废弃旧连接，避免迟到响应污染新请求。

## 3. 仿真实现

### 客户端

`src/websocket_control/src/woosh_chassis/protocol.py`：

- `Client.request()`：发送带 `sn` 的请求并检查类型、序号和 `ok`。
- `Client.twist()`：发送 `woosh.robot.Twist`。
- `Client.feedback()`：读取并校验 `PoseSpeed`。
- `Client.poses()`：使用独立连接发送 `woosh.Subscription` 并读取推送。

`scripts/chassis_client.py`：

- 订阅 ADEV 的 `/cmd_vel`。
- 订阅 `robot_control` 发布的 `chassis/permit`。
- 控制权、指令新鲜度和速度限幅通过后才发送速度。
- 读取模拟或真实服务端反馈，发布 `chassis/pose_speed`。
- 断线、重连、控制权丢失和过期指令均输出零速。

### 模拟服务端

`src/websocket_control/src/woosh_chassis/simulator.py` 和 `scripts/chassis_sim.py`：

- 仅监听回环地址。
- 速度请求必须先由该连接发送零速。
- 同一时间只允许一个控制连接。
- 将速度交给 ROS `chassis/applied`，等待 Gazebo 里程计确认。
- watchdog 过期后发布零速。
- 连接关闭时停车并释放控制权。
- `PoseSpeed` 来自 `/state_estimation`，没有伪造成功运动响应。

## 4. 启动和参数

单车：

```bash
cd ~/projects/robot-exploration/CV_PROJECT
source /opt/ros/noetic/setup.bash
source ~/dependencies/rotors_ws/devel/setup.bash --extend
source ../autonomous_exploration_development_environment/devel/setup.bash --extend
source ../tare_planner/devel/setup.bash --extend
source devel/setup.bash --extend

bash scripts/garage_control.sh headless
```

真实服务端替换：

```bash
roslaunch websocket_control garage_control.launch \
  gui:=false chassis_simulate:=false \
  chassis_url:=ws://机器人地址:端口/
```

双车：

```bash
roslaunch multi_robot explore.launch policy:=cooperative gui:=false
```

双车真实地址使用：

```bash
roslaunch multi_robot explore.launch policy:=cooperative \
  chassis_simulate:=false \
  robot_1_chassis_url:=ws://机器人一地址:端口/ \
  robot_2_chassis_url:=ws://机器人二地址:端口/
```

地址、鉴权、端口和额外握手必须以现场设备版本为准。

## 5. 操作

```bash
rosrun websocket_control teleop_client.py status
rosrun websocket_control teleop_client.py resume
rosrun websocket_control teleop_client.py takeover
rosrun websocket_control teleop_client.py standby
```

键盘窗口中按住 W/S 前后移动、A/D 转向，释放按键停车。关闭窗口或连接断开后进入待机。点击“恢复探索”后等待新的 TARE 或团队路径。

## 6. 仿真验收

目标导航、运动中断线、超时、异常应答、输入中断、显式恢复和团队接手均完成 Garage 实测。[逐项里程计证据](evidence/garage_ws_acceptance/README.md)

以下为前期回环和集成检查。

| 项目 | 结果 |
|---|---|
| 官方协议回环正常请求 | 通过 |
| 订阅和 PoseSpeed 反馈 | 通过 |
| 超时、错误序号、异常响应 | 通过 |
| 断线停车和重连零速 | 通过 |
| 单车 WebSocket 前进 | 通过，里程计约移动 0.68 m |
| 单车键盘接管 | 通过，自动按键测试移动约 0.38 m |
| 双车速度隔离 | 通过，一号车约 0.20 m，二号车 0 m |
| 双车协同模式 | 通过，两车均为 auto |
| 协同任务分配 | 通过，任务 1 和 5，路线约 12.3 m 和 11.1 m |

双车修复：

1. `robot.launch` 将 `team_control` 正确传入每个 `manual_control`。
2. 团队扫描和扫描里程计改用 0.08 秒容差的 `ApproximateTimeSynchronizer`。
3. 复验：两车 `/team/mode` 均为 `auto`；`revision=61`，两车分别保持任务 1 和 5，原因为 `retain`。

## 7. 实机待确认清单

以下内容需现场设备确认：

- WebSocket URL、端口和鉴权方式。
- 是否必须先调用工作模式或控制模式接口。
- 是否允许并发请求。
- 是否保证零速后 1 秒自动停车。
- 断线后的制动策略。
- PoseSpeed 推送频率、字段命名版本和地图坐标定义。
- mileage 的累计规则和复位时机。
- 速度上限、加速度限制和碰撞保护。
- 双机器人设备级控制权仲裁。

部署前应在空旷区域低速验证零速、单步前进、旋转、反馈一致性、断线停车、重连和人工接管。未确认前不要把仿真限速视为实机安全上限。
