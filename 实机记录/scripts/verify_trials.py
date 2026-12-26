"""复核 12 月 25 日三组实机归档；--plot 输出累计里程对比图。"""

import argparse
import csv
import json
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1] / "records"
TRIALS = ("220035_737117", "213540_372709", "222339_615344")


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
                raise ValueError(f"{trial}：定位时序或参考系异常")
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
            raise ValueError(f"{trial}：配对帧数与记录不符")
        single = sum(n == 1 for _, n in data["paths"])
        if len(data["paths"]) != counts["/path"] or single != summary["single_point_paths"]:
            raise ValueError(f"{trial}：路径统计与记录不符")
        metrics = summary["motion"]
        np.testing.assert_allclose([dist[-1], moving],
                                   [metrics["estimated_distance_m"], metrics["linear_motion_sec"]],
                                   atol=0.001)
        print(f"{trial[:6]}：{len(pose)} 对，{len(points):,} 点，"
              f"里程 {dist[-1]:.3f} m，移动 {moving:.3f} s，单点路径 {single}/{len(data['paths'])}")


def plot(output):
    import matplotlib.pyplot as plt
    from matplotlib import font_manager

    available = {f.name for f in font_manager.fontManager.ttflist}
    fonts = ["Microsoft YaHei", "Noto Sans CJK SC", "SimHei", "WenQuanYi Micro Hei"]
    plt.rcParams["font.family"] = next((f for f in fonts if f in available), "sans-serif")
    fig, ax = plt.subplots(figsize=(12, 5.4), dpi=180, facecolor="#091928")
    ax.set_facecolor("#091928")
    fig.subplots_adjust(left=.08, right=.96, bottom=.20, top=.79)
    fig.text(.08, .89, "三轮实机探索  /  底盘累计里程", color="white", size=20, weight="bold")
    fig.text(.08, .825, "横轴从每轮首条底盘反馈计时，包含启动准备和停留。曲线越平，行驶距离增加越少。",
             color="#b0c8d6", size=10)
    for trial, color in zip(TRIALS, ("#ffb65c", "#71e1d2", "#b8a5ff")):
        time, distance, _, _ = load_curve(ROOT / ("trial_20261225_" + trial))
        label = ":".join(trial[i:i+2] for i in (0, 2, 4))
        ax.plot(time, distance, color=color, lw=2.3, label=f"{label}   {distance[-1]:.2f} m")
        ax.scatter(time[-1], distance[-1], s=34, color=color)
    ax.legend(loc="upper left", frameon=False, labelcolor="linecolor", fontsize=10)
    ax.set(xlim=(0, 200), ylim=(0, 25), xticks=np.arange(0, 201, 20))
    ax.grid(alpha=.16)
    ax.tick_params(colors="#b0c8d6", length=0, pad=6)
    for spine in ax.spines.values():
        spine.set_visible(False)
    ax.set_xlabel("经过时间 / s", color="white")
    ax.set_ylabel("累计里程 / m", color="white")
    fig.text(.08, .037, "按线速度绝对值积分，超过 0.5 秒的反馈间隔不计入里程。平段可能包含原地转向或反馈缺失。",
             color="#b0c8d6", size=9)
    fig.savefig(output)
    plt.close(fig)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--plot", type=Path, help="输出 PNG 路径，需要 Matplotlib 和中文字体")
    args = parser.parse_args()
    verify()
    if args.plot:
        plot(args.plot)
