# multi_robot

Garage 双车 ROS 包。它只启动一个 Gazebo 世界，在 `/robot_1` 和 `/robot_2` 下生成独立传感器、TF、里程计和局部规划接口，并由团队协调器共用地图和分配探索目标。

- `launch/`：Garage 世界、单车实例和团队探索入口。
- `config/`：团队地图与分配参数。
- `src/`：ADEV 接口桥和网格/协同调度实现。
- `scripts/`：传感器描述、协调器和 M1 验收程序。
- `rviz/`：单车隔离与双车协同显示配置。
- `test/`：网格、前沿和仿真场景检查程序。

操作步骤见 `docs/M1双车隔离操作.md` 和 `docs/双车协同探索操作.md`。
