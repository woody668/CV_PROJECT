# 评价 launch 文件

- `collector.launch`：记录上游 TARE 发布的体积、路程、仿真时长、运行耗时和完成状态。
- `single_robot_collector.launch`：按 map 体素统计单车点云并记录里程计。
- `multi_robot_collector.launch`：统计双车观测并集、重复观测、里程和团队状态。

M4 launch 节点在运行达到仿真时长预算后自动退出并写入摘要。
