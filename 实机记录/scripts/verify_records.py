"""本地复核历史传感器、规划与碰撞记录，不连接 ROS 或设备。"""

import csv
import json
import math
from collections import Counter
from itertools import groupby
from pathlib import Path

import numpy as np

from trial_heading import ChassisHeading, MAX_DIRECTION_ERROR, wrap

ROOT = Path(__file__).resolve().parents[1] / "records"
INCIDENT = ROOT / "碰撞复盘_20261224_202746/telemetry.json"


def read(path):
    return json.loads(path.read_bytes())


def check(condition, message):
    if not condition:
        raise ValueError(message)


def sensors():
    mid = read(ROOT / "MID360_静态_20261220_150848/summary.json")
    for topic in ("lidar", "imu"):
        s = mid[topic]
        check(s["seq_gaps"] == s["noninc"] == 0, topic + " 时序异常")
        print(f"MID-360 {topic}: {s['n']} 条，{s['hz']} Hz")

    folder = ROOT / "FASTLIO_静态_20261220_1517"
    s = read(folder / "summary.json")
    drift = np.genfromtxt(folder / "drift.csv", delimiter=",", names=True)
    with (folder / "voxels.csv").open(encoding="utf-8") as f:
        voxels = sum(1 for _ in csv.DictReader(f))
    check(len(drift) == s["common_stamps"] == s["odom"]["n"] == s["registered"]["n"],
          "FAST-LIO 配对数不一致")
    check(voxels == s["plotted_voxels"], "体素数不一致")
    xyz = np.column_stack([drift[key] for key in ("dx_mm", "dy_mm", "dz_mm")])
    offsets = np.linalg.norm(xyz, axis=1)
    horizontal = np.linalg.norm(xyz[-1, :2])
    np.testing.assert_allclose(offsets, drift["offset_mm"], atol=2e-6)
    np.testing.assert_allclose(
        [horizontal, offsets[-1], offsets.max(), drift["rotation_deg"].max()],
        [s["end_xy_mm"], s["end_mm"], s["max_mm"], s["max_angle_deg"]], atol=2e-6,
    )
    print(f"FAST-LIO: {len(drift)} 对，{voxels} 个体素，末帧水平 {horizontal:.2f} mm，"
          f"末帧 / 最大三维偏移 {offsets[-1]:.2f} / {offsets.max():.2f} mm")


def nonzero(row):
    return bool(row["tip"] and np.linalg.norm(row["tip"][:2]) > 0.01)


def plan(case):
    folder = ROOT / "规划_20261220" / case
    s = read(folder / "summary.json")
    graph = read(folder / "graph.json")
    paths = read(folder / "paths.json")
    control = {"/cmd_vel", "/base_cmd_vel", "/chassis/permit"}
    for side in ("publishers", "subscribers"):
        check(control.isdisjoint(graph[side]), case + " 发现控制话题")
    check(graph["subscribers"]["/cv_preview/hypothetical_twist"] == ["/cv_static_preview"],
          case + " 假设速度订阅者异常")
    check(len(paths) == s["counts"]["adev"], case + " 路径数量不一致")
    total = sum(map(nonzero, paths))
    check(total == s["path_nonzero"], case + " 非零末端计数不一致")
    for name in ("terrain", "ext"):
        h = np.load(folder / (name + ".npy"), allow_pickle=False)[:, 3]
        stats = s[name]
        check((len(h), (h > 0.15).sum(), (h <= 0.10).sum()) ==
              (stats["total"], stats["gt_015"], stats["le_010"]), case + " 地形统计不一致")
    print(f"{case}: 输入 {s['counts']['input']}，全部路径中末端超过 1 cm {total}/{len(paths)}")
    if "gate" not in s:
        return

    targets = read(folder / "targets.json")
    reasons = Counter(t["reason"] for t in targets)
    check(reasons == s["gate"] and reasons["accepted"] == s["counts"]["target"],
          case + " 目标统计不一致")
    initial = [t for t in targets if t["point"] == [12, 0, 0]]
    check(all(t["reason"] != "accepted" for t in initial), case + " 初始化目标被放行")
    ready = [p for p in paths if p["target"] and p["tare_n"] > 1]
    zeros = [p for p in ready if not nonzero(p)]
    check(all(p["n"] == 1 and p["tip"] == [0, 0, 0] for p in zeros), case + " 存在其他短路径")
    runs = [len(list(group)) for ok, group in groupby(ready, nonzero) if not ok]
    hits = len(ready) - len(zeros)
    print(f"  拦截 {len(initial)} 个 12 m 目标，放行 {reasons['accepted']} 个目标；"
          f"就绪后 {hits}/{len(ready)} ({hits/len(ready):.2%}) 有路径，"
          f"仅原点 {len(zeros)} 次，分 {len(runs)} 段，最长 {max(runs, default=0)} 次")
    pair = s["pair"]
    route = np.array(pair["adev"][1])[:, :2]
    length = np.linalg.norm(np.diff(route, axis=0), axis=1).sum()
    dist = np.linalg.norm(np.array(pair["target"][:2]) - pair["pose"][:2])
    print(f"  就绪后不同目标 {len(set(tuple(p['target']) for p in ready))} 个；"
          f"快照路径 {length:.4f} m，目标距离 {dist:.4f} m，末帧点数 {paths[-1]['n']}")


def first_direction_alert(data, sensor_x):
    """以片段首帧对齐。只用当时已收到的底盘反馈，不借用下一帧数据。"""
    heading = ChassisHeading(sensor_x)
    feedback = iter(data["fb"])
    current = next(feedback, None)
    for sample in data["samples"]:
        t = sample[0]
        while current is not None and current[0] <= t:
            stamp, speed, rate, theta = current
            heading.feedback(stamp, theta, speed, rate)
            current = next(feedback, None)
        chassis = heading.at(t)
        if chassis is None:
            continue
        theta, _, _, position = chassis
        _, _, error = heading.update(sample[9:12], theta, position)
        if error is not None and abs(error) > MAX_DIRECTION_ERROR:
            return t, math.degrees(error)
    raise ValueError("碰撞片段中没有发现行驶方向异常")


def incident():
    data = read(INCIDENT)
    samples = data["samples"]
    last = max(i for i, path in enumerate(data["path"]) if path[1] > 1)
    stamp, _, x, y = data["path"][last]
    lost = data["path"][last + 1][0]
    before = max(row for row in samples if row[0] <= stamp)
    after = next(row for row in samples if row[0] >= lost)
    path = before[11] + math.atan2(y, x)
    motion = math.atan2(after[10] - before[10], after[9] - before[9])
    delta = abs(math.degrees(wrap(motion - path)))
    zero = next(t for t, v, w in data["cmd"] if t >= lost and v == w == 0)
    still = next(t for t, v, *_ in data["fb"] if t >= zero and v == 0)
    alert, error = first_direction_alert(data, .17)
    check(alert < stamp, "方向异常未能在最后一条有效路径前识别")
    print(f"碰撞片段：{len(samples)} 帧，最后一条多点路径与雷达位移相差 {delta:.1f}°，"
          f"墙距 {before[1]*100:.1f} → {after[1]*100:.1f} cm。")
    print(f"单点路径 {lost:.3f} s，规划零速 {zero:.3f} s，底盘首次反馈线速度为零 {still:.3f} s。")
    print(f"按片段首帧对齐、前置 0.17 m 复算：{alert:.3f} s 识别方向偏差 {error:.1f}°。")


if __name__ == "__main__":
    from verify_trials import verify

    verify()
    sensors()
    for case in ("replay02", "live01", "replay03", "live02"):
        plan(case)
    if INCIDENT.is_file():
        incident()
    print("归档复核通过。")
