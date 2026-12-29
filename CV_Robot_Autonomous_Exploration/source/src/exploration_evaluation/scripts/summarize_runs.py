#!/usr/bin/env python3

import argparse
import json
import math
import statistics
import sys


METRICS = (
    "explored_volume_m3",
    "travel_distance_m",
    "planner_runtime_sec",
    "elapsed_sim_time_sec",
    "completion_time_sec",
    "time_to_target_volume_sec",
)


def load_summaries(paths):
    summaries = []
    for path in paths:
        with open(path, encoding="utf-8") as source:
            item = json.load(source)
        summaries.append(item)
    return summaries


def summarize_group(summaries):
    completed = sum(bool(run.get("exploration_finished")) for run in summaries)
    result = {
        "run_count": len(summaries),
        "completed_count": completed,
        "completion_rate": completed / len(summaries) if summaries else None,
        "metric_population": "all_recorded_runs",
        "metrics": {},
    }
    for metric in METRICS:
        values = []
        for run in summaries:
            value = run.get(metric)
            if isinstance(value, (int, float)) and math.isfinite(value):
                values.append(float(value))
        result["metrics"][metric] = {
            "count": len(values),
            "mean": statistics.mean(values) if values else None,
            "median": statistics.median(values) if values else None,
            "sample_stddev": statistics.stdev(values) if len(values) > 1 else None,
            "min": min(values) if values else None,
            "max": max(values) if values else None,
        }
    return result


def aggregate(summaries):
    groups = {}
    for run in summaries:
        key = (
            run.get("scenario", "unspecified"),
            run.get("method", "unspecified"),
            run.get("target_volume_m3"),
            run.get("wall_time_budget_sec"),
            run.get("adev_commit", ""),
            run.get("tare_commit", ""),
        )
        groups.setdefault(key, []).append(run)
    return {
        "run_count": len(summaries),
        "groups": [
            {
                "scenario": scenario,
                "method": method,
                "target_volume_m3": target_volume_m3,
                "wall_time_budget_sec": wall_time_budget_sec,
                "adev_commit": adev_commit,
                "tare_commit": tare_commit,
                **summarize_group(runs),
            }
            for (scenario, method, target_volume_m3, wall_time_budget_sec, adev_commit, tare_commit), runs
            in sorted(groups.items(), key=lambda item: tuple(str(value) for value in item[0]))
        ],
    }


def main():
    parser = argparse.ArgumentParser(
        description="Group runs by scene and method and summarize summary.json."
    )
    parser.add_argument("summaries", nargs="+", help="Input summary.json path")
    parser.add_argument("--output", help="JSON output path (default: standard output)")
    args = parser.parse_args()

    result = aggregate(load_summaries(args.summaries))
    output = json.dumps(result, ensure_ascii=False, indent=2, allow_nan=False) + "\n"
    if args.output:
        with open(args.output, "w", encoding="utf-8") as destination:
            destination.write(output)
    else:
        sys.stdout.write(output)


if __name__ == "__main__":
    main()