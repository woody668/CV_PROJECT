"""Verify poses, cloud points and distance in the archived corridor run."""

import csv
import json
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[3] / "results/real_robot"
TRIALS = ("220035_737117",)


def load_curve(folder):
    data = json.loads((folder / "motion.json").read_bytes())
    feedback = data["feedback"]
    t0 = feedback[0][0]
    t = np.array([(row[0] - t0) / 1e9 for row in feedback])
    dt = np.diff(t)
    speed = np.abs([row[1] for row in feedback[:-1]])
    valid = (dt > 0) & (dt <= 0.5)
    distance = np.r_[0, np.cumsum(np.where(valid, speed * dt, 0))]
    moving = dt[valid & (speed > 0.01)].sum()
    return t, distance, moving, data


def verify():
    for trial in TRIALS:
        folder = ROOT / ("trial_20261225_" + trial)
        with np.load(folder / "map_4cm.npz") as d:
            pose, points = d["pose_xyz_xyzw"], d["points_xyz"]
            stamp = d["pose_times_ns"][:, 0]
            np.testing.assert_array_equal(stamp, d["scan_times_ns"][:, 0])
            if not np.all(np.diff(stamp) > 0) or str(d["frame"]) != "map":
                raise ValueError(f"{trial}: invalid timestamps or frame")
        table = np.loadtxt(folder / "trajectory_map.csv", delimiter=",", skiprows=1)
        np.testing.assert_allclose(table[:, 2:9], pose)
        with (folder / "timeline.csv").open(encoding="utf-8-sig") as f:
            xyz = [[float(r[k]) for k in ("x_m", "y_m", "z_m")]
                   for r in csv.DictReader(f) if r["topic"] == "/state_estimation"]
        np.testing.assert_allclose(xyz, pose[:, :3])
        with (folder / "cloud_map_4cm.ply").open("rb") as f:
            for line in f:
                if line.strip() == b"end_header":
                    break
            np.testing.assert_array_equal(np.fromfile(f, "<f4").reshape(-1, 3), points)

        _, dist, moving, data = load_curve(folder)
        summary = json.loads((folder / "summary.json").read_bytes())
        counts = summary["message_counts"]
        if not (len(pose) == len(stamp) == counts["/state_estimation"] == counts["/trial/terrain_scan"]):
            raise ValueError(f"{trial}: paired frame count mismatch")
        single = sum(n == 1 for _, n in data["paths"])
        if len(data["paths"]) != counts["/path"] or single != summary["single_point_paths"]:
            raise ValueError(f"{trial}: path summary mismatch")
        metrics = summary["motion"]
        np.testing.assert_allclose([dist[-1], moving],
                                   [metrics["estimated_distance_m"], metrics["linear_motion_sec"]],
                                   atol=0.001)
        print(f"{trial[:6]}: {len(pose)}  pairs, {len(points):,}  points, "
              f"distance  {dist[-1]:.3f} m, moving  {moving:.3f} s, one-point paths  {single}/{len(data['paths'])}")


if __name__ == "__main__":
    verify()
