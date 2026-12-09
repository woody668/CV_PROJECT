# garage_team 规划模块

- `grid.py`：构建共享占据栅格、射线更新、前沿提取和网格路线搜索。
- `coordination.py`：维护稳定任务编号，执行最近任务或 cooperative 任务分配，并处理任务释放、交接及窄道预约。
- `__init__.py`：Python 包入口。

ROS 消息适配和发布由上级目录的 `team_exploration.py` 负责。
