# WebSocket 客户端与服务端

- `websocket_server.py`：处理浏览器连接、模式切换、速度消息和断线状态。
- `teleop_client.py`：提供终端操作客户端。

服务端经 `robot_control` 仲裁控制权，不直接绕过模式管理写入底盘接口。
