# multi_robot 节点脚本

- `sensor_description.py`：按机器人命名空间生成带独立 frame 和插件话题的传感器描述。
- `team_exploration.py`：同步点云与扫描位姿、更新公共地图、分配任务、发布路线/状态/MarkerArray。
- `verify_m1.py`：检查双车模型、传感器、TF、导航接口与控制隔离。

ROS 节点由对应 launch 文件启动。
