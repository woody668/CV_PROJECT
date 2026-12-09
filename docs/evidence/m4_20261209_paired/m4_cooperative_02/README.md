# 单次 M4 配对运行

本目录保存对应运行的 `timeseries.csv` 和 `summary.json`。本轮使用 60 秒仿真时间预算、1 Hz 采样和 0.30 m map 体素；运行方法、配对标签、起点和测得指标记录在 `summary.json` 与同级日志中。

本批双车运行局部规划速度为 1.0 m/s，单车 TARE 使用上游默认 2.0 m/s。指标在仿真预算结束时完整保存；速度不一致和双车关闭异常的影响见上级目录 README 与 `docs/evidence/M4结果分析.md`。