# WebSocket 底盘通信

现场静态检查请用[独立预览流程](../实机记录/docs/05_静态操作与排障.md)，保持底盘隔离。12 月 24–25 日的单车联调结果见[实机探索结果](../实机记录/docs/09_实机探索结果.md)。

## 1. 目标

课程控制层继续使用项目自己的模式和控制权接口，底盘速度统一经过官方 Woosh WebSocket 子集。Gazebo 中的模拟服务端与真实机器人服务端使用同一客户端入口。本次实机已接入定位、点云、TF 和底盘反馈，换设备需重新核对参数和制动。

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

归档位置：`docs/websocket/`。

已阅读并归档：

- `robot_http_api.docx`：ROBOT-API v1.1.1。HTTP 示例不能直接替代 WebSocket 帧定义。
- [Robot Data Dictionary.html](websocket/Robot%20Data%20Dictionary.html)：Woosh 类型和字段定义。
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

### 单车实机接入准备

完整接入顺序、PoseSpeed 静止预检、FAST-LIO/规划/底盘一体化入口、数据归档和 SSH 断开后的服务保持见[实机有界自主流程](../实机记录/docs/08_自主探索.md)。该入口启动前仍要求真实车体尺寸、雷达安装外参、速度反馈和停止行为经过现场核对。

`real_robot.launch` 不启动 Gazebo 或仿真车辆，默认待机，但会启动底盘客户端。2026-12-24 已通过 5480 端口接入；12 月 25 日完成直行、原地转向与多轮自主探索，发生过一次碰墙。完整记录见[实机结果](../实机记录/docs/09_实机探索结果.md)及[碰撞与仿真回归](../实机记录/records/仿真回归_20261225/README.md)。后续换设备仍需按实际车体和现场重新核对参数。

先查询底盘反馈：

```bash
rosrun websocket_control inspect_chassis.py ws://机器人地址:端口/ --count 5
```

该工具只发送 `woosh.robot.PoseSpeed` 查询。输出的 `observed_poll_hz` 是本次主动查询频率，包含网络往返时间，并非底盘推送频率。官方资料里的机器人地址占位符需要替换成设备实际地址；本地模拟端和真实设备可能有不同的鉴权、控制模式及消息版本。

下方是单独调用 launch 的接口示例，要求外部提供定位、配准点云和 TF。独立 launch 线速度、角速度上限默认分别为 0.5 m/s、0.5 rad/s。`trial.sh` 从私有配置显式传入两个上限，模板为 0.05 m/s、0.5 rad/s。

```bash
roslaunch websocket_control real_robot.launch \
  chassis_url:=ws://机器人地址:端口/ \
  linear_limit:=线速度上限 angular_limit:=角速度上限 \
  vehicle_length:=车长 vehicle_width:=车宽 \
  sensor_offset_x:=雷达X偏移 sensor_offset_y:=雷达Y偏移 camera_offset_z:=相机Z偏移 \
  odom_topic:=/实际里程计话题 registered_scan_topic:=/实际配准点云话题
```

外部输入为同一时基的里程计、配准点云和 TF；重映射只改变话题名。ADEV 发布 `sensor → vehicle` 和 `sensor → camera`，`sensorScanGeneration` 生成 `/state_estimation_at_scan` 和 `/sensor_scan`。

使用一键入口时，`trial_ros.py` 在底盘反馈可用时优先结合新鲜的 `/joint_states` 中 `neck_yaw` 对齐车头，缺失时依据底盘航向变化估计，`sensor` 与底盘同向，实际转头姿态单独发布为 `lidar_head`。控制器独占 `/chassis/permit`。ADEV 和底盘客户端共同订阅 `/stop`；解除停车后等待新速度。实机采用墙钟，`/use_sim_time=false`。

单独使用 launch 时默认 `enable_tare:=false`；可显式传入 `enable_tare:=true tare_scene:=场景配置名`。一键入口启用 `trial` 和 `enable_tare`，使用 `indoor.yaml` 及 2 m 前视。`garage` 为上游仿真场景配置，其覆盖范围和坐标不可直接当作实机场景参数。完成场景参数、机器人尺寸、雷达外参、定位质量和底盘行为核对后再进行现场探索。

双车命令 `roslaunch multi_robot explore.launch policy:=cooperative gui:=false` 用于 Garage 仿真。课程实机接入仅覆盖单车。

### 本地检查结果

控制器请求已用回环端检查：只读查询发送 `woosh.robot.PoseSpeed`，没有 `Twist`。2026-12-25 另外实机观察到自主运动、底盘速度反馈和配对定位点云，见[三轮分析](../实机记录/docs/09_实机探索结果.md)。这不代表新场地已验证；头部偏移、低矮障碍和断线重连仍是遗留项。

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

## 7. 实机接口边界与遗留项

12 月 25 日的单车现场记录已覆盖反馈、运动和点云。以下接口项来自移植审查；更换设备、固件或网络后需重新核对：

- WebSocket URL、端口和鉴权方式。
- 是否必须先调用工作模式或控制模式接口。
- 是否允许并发请求。
- 是否保证零速后 1 秒自动停车。
- 断线后的制动策略。
- PoseSpeed 推送频率、字段命名版本和地图坐标定义。
- mileage 的累计规则和复位时机。
- 速度上限、加速度限制和碰撞保护。
- 双机器人设备级控制权仲裁。

当时执行过低速直行、原地转向及自主探索。曾因异常方向停车，也发生过碰墙；自主探索不能据此视为无人值守安全。设备级零速、故障制动、网络重连和人工接管的完整验收记录仍不齐全。复用时按该机说明和现场条件核查，不沿用仿真限速作为实机认证值。
