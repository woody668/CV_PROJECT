# 双车启动文件

- `garage.launch`：只创建一次 Garage 世界，并按独立命名空间生成两车；可设置两车起点。
- `robot.launch`：可重复包含的单车实例，负责模型、传感器、上游局部规划和接口桥接。
- `explore.launch`：在 Garage 双车栈上启动 `nearest` 或 `cooperative` 团队协调器，并可启用 RViz。
- `max_speed` 参数设置两车 ADEV 局部规划速度；M4 复测使用 2.0 m/s，与单车上游默认值一致。普通双车启动默认仍为 1.0 m/s。

常用入口由 `scripts/team_garage.sh` 调用。
