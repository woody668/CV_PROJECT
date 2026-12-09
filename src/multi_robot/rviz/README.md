# RViz 配置

- `garage.rviz` 查看双车模型、TF、点云和局部规划状态。
- `explore.rviz` 额外查看公共占据地图、两车任务路线、候选前沿编号与分配原因、窄道占用和等待状态。

固定坐标系为 `map`。新显示项通过 ROS MarkerArray 话题 `/team/frontiers` 提供。
