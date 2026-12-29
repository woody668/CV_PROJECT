#!/usr/bin/env python3
"""Summarize historical M4 runs and compare their means."""
import argparse
import json
import math
import random
import statistics
from pathlib import Path

METRICS = (
    "union_volume_m3",
    "distance_total_m",
    "overlap_ratio",
    "new_volume_per_meter_m3",
    "waiting_seconds",
    "min_separation_m",
    "elapsed_sim_time_sec",
    "wall_elapsed_sec",
)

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


def percentile(values, fraction):
    ordered = sorted(values)
    if not ordered:
        return None
    position = (len(ordered) - 1) * fraction
    lower = math.floor(position)
    upper = math.ceil(position)
    if lower == upper:
        return ordered[lower]
    return ordered[lower] + (ordered[upper] - ordered[lower]) * (position - lower)


def paired_bootstrap(runs, first_method, second_method, metric, seed=20261209, draws=20000):
    first = {run.get("random_seed_label"): run for run in runs if run.get("method") == first_method}
    second = {run.get("random_seed_label"): run for run in runs if run.get("method") == second_method}
    pairs = []
    for pair_id in sorted(set(first) & set(second)):
        a = first[pair_id].get(metric)
        b = second[pair_id].get(metric)
        if finite(a) and finite(b):
            pairs.append((pair_id, float(a) - float(b)))
    if not pairs:
        return {"pair_count": 0, "pairs": [], "mean_difference": None, "ci95": None}

    differences = [difference for _, difference in pairs]
    rng = random.Random(seed)
    boot_means = [statistics.mean(rng.choices(differences, k=len(differences))) for _ in range(draws)]
    return {
        "pair_count": len(pairs),
        "difference_direction": f"{first_method} - {second_method}",
        "pairs": [{"pair_id": pair_id, "difference": difference} for pair_id, difference in pairs],
        "mean_difference": statistics.mean(differences),
        "ci95": [percentile(boot_means, 0.025), percentile(boot_means, 0.975)],
        "bootstrap_draws": draws,
        "bootstrap_seed": seed,
    }

def main():
    parser = argparse.ArgumentParser(description="Summarize historical Garage groups")
    parser.add_argument("summaries", nargs="+", type=Path)
    parser.add_argument("--output", required=True, type=Path)
    args = parser.parse_args()
    runs = load(args.summaries)
    groups = {}
    for run in runs:
        groups.setdefault(run.get("method", "unknown"), []).append(run)
    group_result = {method: describe(items) for method, items in sorted(groups.items())}
    paired = {}
    comparisons = (("cooperative", "nearest"), ("nearest", "single_tare"), ("cooperative", "single_tare"))
    for first_method, second_method in comparisons:
        name = f"{first_method}_minus_{second_method}"
        paired[name] = {
            metric: paired_bootstrap(runs, first_method, second_method, metric)
            for metric in METRICS
        }
    budgets = sorted({run.get("sim_time_budget_sec") for run in runs if finite(run.get("sim_time_budget_sec"))})
    result = {
        "protocol": {
            "scenario": "garage",
            "voxel_resolution_m": 0.30,
            "runs_per_method": max((len(items) for items in groups.values()), default=0),
            "sim_time_budgets_sec": budgets,
            "paired_by": "random_seed_label",
            "bootstrap_unit": "paired run",
        },
        "run_count": len(runs),
        "groups": group_result,
        "paired_differences": paired,
        "interpretation": {
            "positive_union_volume": "Larger union volume means more space observed within the same time budget.",
            "lower_overlap_ratio": "Lower overlap means less shared observation between robots.",
            "waiting_seconds": "Interpret total yield time alongside clearance and task state.",
            "min_separation_m": "Minimum odometry separation. Check Gazebo contacts to detect collisions.",
            "bootstrap_ci": "Resample paired differences with the same pair_id identifier. Treat small-sample intervals as descriptive.",
        },
    }
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(result, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(result, ensure_ascii=False, indent=2))

if __name__ == "__main__":
    main()
