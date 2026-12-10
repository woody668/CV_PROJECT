# 评价脚本

- `collect_metrics.py`：采集上游 TARE 的单车评价话题。
- `multi_robot_metrics.py`：从单车或双车注册点云、里程计和团队状态中生成统一时间序列与摘要。
- `summarize_runs.py`：汇总原始单车 TARE 运行。
- `summarize_m4.py`：按方法汇总 M4，并按 `random_seed_label` 对配对差值进行 bootstrap。

运行记录输出到 `~/.ros/exploration_evaluation/`，无需放进 Git 才能执行。

`record_team_demo.py` 在 cooperative 运行期间读取团队状态中的实测位姿和目标，将真实轨迹和任务绘成 GIF。另开已加载 ROS 的终端，执行 `python3 src/exploration_evaluation/scripts/record_team_demo.py 已有输出目录 --duration 50`。
