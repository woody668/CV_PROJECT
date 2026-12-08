#!/usr/bin/env python3
"""汇总 M4 三组运行，并给出组间均值差异。"""
import argparse
import json
import math
import statistics
from pathlib import Path

METRICS = ("union_volume_m3", "distance_total_m", "overlap_ratio", "new_volume_per_meter_m3", "waiting_seconds", "min_separation_m")

def finite(value):
    return isinstance(value, (int, float)) and math.isfinite(value)

def load(paths):
    result = []
    for path in paths:
        with open(path, encoding="utf-8") as source:
            item = json.load(source)
        item["summary_path"] = str(path)
        result.append(item)
    return result

def describe(items):
    output = {"run_count": len(items), "metrics": {}}
    for metric in METRICS:
        values = [float(item[metric]) for item in items if finite(item.get(metric))]
        output["metrics"][metric] = {"count": len(values), "mean": statistics.mean(values) if values else None, "sample_stddev": statistics.stdev(values) if len(values) > 1 else None, "min": min(values) if values else None, "max": max(values) if values else None}
    return output

def main():
    parser = argparse.ArgumentParser(description="汇总 M4 Garage 三组结果")
    parser.add_argument("summaries", nargs="+", type=Path)
    parser.add_argument("--output", required=True, type=Path)
    args = parser.parse_args()
    runs = load(args.summaries)
    groups = {}
    for run in runs:
        groups.setdefault(run.get("method", "unknown"), []).append(run)
    group_result = {method: describe(items) for method, items in sorted(groups.items())}
    means = {method: {metric: info["metrics"][metric]["mean"] for metric in METRICS} for method, info in group_result.items()}
    reference = means.get("single_tare") or means.get("tare") or {}
    differences = {}
    for method, values in means.items():
        if method in ("single_tare", "tare"):
            continue
        differences[method] = {metric: (values.get(metric) - reference.get(metric) if finite(values.get(metric)) and finite(reference.get(metric)) else None) for metric in METRICS}
    result = {"protocol": {"scenario": "garage", "voxel_resolution_m": 0.30, "runs_per_method": 3, "time_budget_sec": 60}, "run_count": len(runs), "groups": group_result, "mean_difference_from_single_tare": differences, "interpretation": {"positive_union_volume": "同一时长内并集体积更大表示团队观测范围更大。", "lower_overlap_ratio": "重复观测比例更低表示两车观测更互补。", "waiting_seconds": "让行等待累计值，需结合安全间距和任务状态解释。", "min_separation_m": "里程计采样的最小平面距离；它不等同于碰撞事件。"}}
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(result, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(result, ensure_ascii=False, indent=2))

if __name__ == "__main__":
    main()
