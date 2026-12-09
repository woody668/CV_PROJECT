# ROS 功能包

本目录是 Catkin 源码空间，包含四个课程功能包：

- `exploration_evaluation`：单车与多车探索评价记录、汇总。
- `multi_robot`：Garage 双车仿真、共享地图、任务分配、接口桥接和 RViz 可视化。
- `robot_control`：手动、待机和自主模式的控制权仲裁。
- `websocket_control`：WebSocket 远程操作服务与客户端。

上游 ADEV、TARE 和 RotorS 作为并列仓库/工作区依赖，不复制到此目录。编译入口是仓库根目录的 `catkin_make`。
