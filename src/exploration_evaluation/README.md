# exploration_evaluation

记录器订阅 ROS 传感器和探索状态，按运行保存 CSV 与 JSON；汇总器对多轮运行作描述统计及 M4 配对 bootstrap 比较。M4 验收入口会在传感器就绪后将仿真车辆从待机切换为自主探索。双车默认按可达前沿耗尽或仿真时间上限结束。旧版三组结果可用 summarize_m4.py 离线读取。

- `launch/`：单车 TARE、单机器人通用和双车记录器入口。
- `scripts/`：采集器及汇总程序。

M4 默认用 map 坐标系中的 0.30 m 体素统计点云观测并集；规则和字段见 `docs/评价方案.md`。
