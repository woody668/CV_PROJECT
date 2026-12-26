# 评价 launch 文件

- `collector.launch`：记录上游 TARE 发布的体积、路程、仿真时长、运行耗时和完成状态。
- `single_robot_collector.launch`：按 map 体素统计单车点云并记录里程计。
- `multi_robot_collector.launch`：统计双车观测并集、重复观测、里程和团队状态。

双车记录器在可达前沿耗尽或时间到时退出并写入摘要；单车记录器按时间退出。

`m4_world.launch` 为配对实验启动待机车辆。记录器在 `release_from_standby:=true` 时等待真实反馈，保存起点和限速，然后启动探索。日常记录默认只采样。
