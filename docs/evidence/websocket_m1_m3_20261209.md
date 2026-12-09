# WebSocket 底盘通信与双车协同验收记录

## 环境

- Ubuntu-20.04-Robot
- ROS Noetic
- Gazebo Garage
- 无界面 Xvfb
- 两个逻辑 CPU、低优先级
- ADEV 和 TARE 上游算法源码保持不变

## 协议测试

`src/websocket_control/test/test_chassis_protocol.py -v`：

```text
Ran 2 tests in 0.400s
OK
```

覆盖正常请求、订阅、控制权隔离、watchdog、断线、超时、错误序号和异常响应。

## 单车

链路：

```text
/pathFollower -> /cmd_vel -> chassis_client
chassis_sim -> /chassis/applied -> vehicleSimulator
vehicleSimulator -> state_estimation -> chassis_sim PoseSpeed
```

WebSocket 限时前进约 1.25 秒，里程计约移动 0.68 m。键盘自动化测试移动约 0.38 m，回包模式为 `manual`；释放后显式 `resume` 返回 `auto`。

## 双车隔离

同一个 Gazebo 世界和仿真时钟中：

- 一号车使用项目端口 8771、官方协议端口 8871。
- 二号车使用项目端口 8772、官方协议端口 8872。
- 一号车控制约 1 秒，位移约 0.20 m。
- 二号车位移为 0 m。
- 两个 PoseSpeed 分别返回 `robotId=1`、`robotId=2`。

## 双车协同

修复 launch 参数传递和同步容差后：

```json
{
  "policy": "cooperative",
  "revision": 61,
  "robots": {
    "robot_1": {"mode": "auto", "task": 1, "reason": "retain", "route_m": 12.3},
    "robot_2": {"mode": "auto", "task": 5, "reason": "retain", "route_m": 11.1}
  }
}
```

两车 `/team/mode` 均为 `auto`，协同节点不再报告 `unavailable`。

## 限制

本轮记录验证的是仿真端协议兼容和 ROS 接线。真实设备的鉴权、端口、底盘制动、速度上限和版本差异仍需实机确认。
