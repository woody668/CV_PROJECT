"""在专用 ROS 图上做静态规划；两个输入模式都没有底盘驱动。"""

import os, sys, json, time, signal, subprocess, xmlrpc.client, socket
from pathlib import Path
from collections import Counter, deque
import numpy as np
from scipy.spatial.transform import Rotation
import rospy
import message_filters
from nav_msgs.msg import Odometry, Path as Route
from geometry_msgs.msg import PointStamped, TwistStamped
from sensor_msgs.msg import Imu, PointCloud2, PointField
from std_msgs.msg import Header
from tf2_msgs.msg import TFMessage
from geometry_msgs.msg import TransformStamped

mode, case, workspace = sys.argv[1:]
assert mode in ("replay", "live") and Path(case).name == case
base = Path(__file__).resolve().parent
ws = Path(workspace).resolve()
out = base.parents[2] / "preview_runs" / case
out.parent.mkdir(exist_ok=True)
out.mkdir()
os.chdir(out)
uri = "http://127.0.0.1:18438"
assert os.environ["ROS_MASTER_URI"] == uri and os.environ["ROS_IP"] == "127.0.0.1"
with socket.socket() as sock:
    sock.bind(("127.0.0.1", 18438))
master = xmlrpc.client.ServerProxy(uri)
procs = []


def spawn(name, args, limit=78):
    log = open(name + ".log", "xb")
    p = subprocess.Popen(
        ["timeout", "-s", "INT", "-k", "12", str(limit)] + list(map(str, args)),
        start_new_session=True,
        stdout=log,
        stderr=subprocess.STDOUT,
    )
    procs.append(p)
    return p


def check_graph():
    pub, sub, _ = master.getSystemState("/cv_preview")[2]
    assert not any(t in ["/cmd_vel", "/base_cmd_vel", "/chassis/permit"] for t, n in pub + sub)
    listeners = dict(sub).get("/cv_preview/hypothetical_twist", [])
    if any(n != "/cv_static_preview" for n in listeners):
        raise RuntimeError("unexpected preview subscriber")
    return {"publishers": dict(pub), "subscribers": dict(sub)}


def level(acc):
    up = np.array(acc, dtype=float)
    up /= np.linalg.norm(up)
    y = np.cross(up, [1.0, 0.0, 0.0])
    y /= np.linalg.norm(y)
    return np.array([np.cross(y, up), y, up])


def xyz(m, intensity=False):
    fields = {f.name: f.offset for f in m.fields}
    return np.column_stack(
        [
            np.ndarray(m.width * m.height, "<f4", m.data, fields[k], (m.point_step,))
            for k in (["x", "y", "z", "intensity"] if intensity else ["x", "y", "z"])
        ]
    )


def vec(p):
    return [p.x, p.y, p.z]


def points(h, pts):
    fields = [
        PointField(k, i * 4, PointField.FLOAT32, 1)
        for i, k in enumerate(("x", "y", "z", "intensity"))
    ]
    return PointCloud2(
        header=h,
        height=1,
        width=len(pts),
        fields=fields,
        is_bigendian=False,
        point_step=16,
        row_step=len(pts) * 16,
        data=np.column_stack((pts, np.zeros(len(pts)))).astype("<f4").tobytes(),
        is_dense=True,
    )


counts = Counter()
cache = {}
data = []
lastpose = [0.0, 0.0, 0.0]
start = 0.0
ready_at = 0.0
raw_targets = []


def gate(m):
    # 仅做预览筛选。TARE 在定位初始化前会发布前方 12 m 的引导点。
    now = time.monotonic()
    dist = float(np.linalg.norm(np.array(vec(m.point)[:2]) - lastpose[:2]))
    reason = "accepted"
    if not ready_at or now - ready_at > 2.0:
        reason = "no_recent_tare_path"
    elif now - cache.get("last_input", 0) > 0.5 or "terrain" not in cache:
        reason = "no_recent_input"
    elif not np.isfinite(dist) or dist > 4.25:
        reason = "outside_local_range"
    raw_targets.append(dict(elapsed=round(now - start, 3), point=vec(m.point), reason=reason))
    if reason == "accepted":
        target_pub.publish(m)


def path(key, m):
    global ready_at
    coords = [vec(pt.pose.position) for pt in m.poses]
    if key == "tare":
        ready_at = time.monotonic() if len(coords) > 1 and m.header.frame_id == "map" else 0.0
    if len(coords) > 1:
        counts[key + "_multi"] += 1
    cache[key] = [m.header.frame_id, coords]
    if key == "adev":
        data.append(
            dict(
                elapsed=round(time.monotonic() - start, 3),
                pose=lastpose.copy(),
                target=cache.get("target"),
                n=len(coords),
                tip=coords[-1] if coords else None,
                tare_n=len(cache.get("tare", [None, []])[1]),
            )
        )
        if len(coords) > 1 and len(cache.get("tare", [None, []])[1]) > 1 and "target" in cache:
            cache["pair"] = {k: cache.get(k) for k in ("tare", "global", "target", "adev")}
            cache["pair"].update(pose=lastpose.copy(), elapsed=data[-1]["elapsed"])
            cache["pair_terrain"] = cache.get("terrain")


def record(m, key):
    counts[key] += 1
    if key in ("terrain", "ext"):
        cache[key] = xyz(m, True)
    elif key == "target":
        cache[key] = vec(m.point)
        if counts["tare_multi"]:
            counts["target_after_plan"] += 1
    elif key in ("tare", "global", "adev"):
        path(key, m)
    elif key == "twist":
        cache.setdefault("speeds", []).append([m.twist.linear.x, m.twist.angular.z])
    elif key == "at_scan":
        cache["at_frame"] = m.child_frame_id


def publish(t, pos, q, cloud):
    M = cache["basis"]
    p = M @ pos
    rot = Rotation.from_matrix(M @ Rotation.from_quat(q).as_matrix() @ cache["mount"].T)
    lastpose[:] = [float(p[0]), float(p[1]), float(rot.as_euler("xyz")[2])]
    h = Header(stamp=t, frame_id="map")
    msg = Odometry(header=h, child_frame_id="sensor")
    msg.pose.pose.position.x, msg.pose.pose.position.y, msg.pose.pose.position.z = p
    r = msg.pose.pose.orientation
    r.x, r.y, r.z, r.w = rot.as_quat()
    tr = TransformStamped(header=h, child_frame_id="sensor")
    tr.transform.translation.x, tr.transform.translation.y, tr.transform.translation.z = p
    tr.transform.rotation = r
    tf_pub.publish(TFMessage([tr]))
    od_pub.publish(msg)
    pc_pub.publish(points(h, cloud @ M.T))
    counts["input"] += 1
    cache["last_input"] = time.monotonic()


def live_pair(o, m):
    if len(accels) < 300:
        return
    q = o.pose.pose.orientation
    q = [q.x, q.y, q.z, q.w]
    if "basis" not in cache:
        g = np.mean(list(accels), axis=0)
        cache["mount"] = level(g)
        cache["basis"] = level(Rotation.from_quat(q).apply(g))
    publish(o.header.stamp, np.array(vec(o.pose.pose.position)), q, xyz(m))


def dump():
    result = dict(
        mode=mode,
        counts=dict(counts),
        basis=cache["basis"].tolist(),
        mount=cache["mount"].tolist(),
        scan_child=cache.get("at_frame"),
        pair=cache.get("pair"),
        last_target=cache.get("target"),
    )
    for key in ["terrain", "ext"]:
        cloud = cache[key]
        h = cloud[:, 3]
        result[key] = {
            "total": len(h),
            "gt_015": int((h > 0.15).sum()),
            "le_010": int((h <= 0.1).sum()),
        }
        if len(h):
            result[key]["z_percentiles"] = np.percentile(cloud[:, 2], [1, 25, 50, 90, 99]).tolist()
        np.save(key + ".npy", cloud)
    if cache.get("pair_terrain") is not None:
        np.save("pair_terrain.npy", cache["pair_terrain"])
    speeds = np.array(cache.get("speeds", []))
    if len(speeds):
        result["peak_abs_preview"] = np.max(np.abs(speeds), axis=0).tolist()
    if data:
        result["path_nonzero"] = sum(
            bool(d["tip"] and np.linalg.norm(d["tip"][:2]) > 0.01) for d in data
        )
    result["gate"] = dict(Counter(t["reason"] for t in raw_targets))
    (out / "targets.json").write_text(json.dumps(raw_targets, indent=2))
    (out / "paths.json").write_text(json.dumps(data))
    (out / "summary.json").write_text(json.dumps(result, indent=2))
    print(json.dumps({k: v for k, v in result.items() if k not in ["basis", "mount", "pair"]}))
    if "pair" in cache:
        print(
            "snapshot",
            [
                (k, r[0], len(r[1]))
                for k, r in cache["pair"].items()
                if k in ["tare", "adev", "global"] and r
            ],
        )


try:
    core = spawn("master", ["rosmaster", "--core", "-p", "18438"], 100)
    for _ in range(80):
        if core.poll() != None:
            raise RuntimeError("master stopped")
        try:
            if master.getPid("/cv_preview")[0] == 1:
                break
        except OSError:
            time.sleep(0.1)
    import uuid

    master.setParam("/cv_preview", "/run_id", str(uuid.uuid4()))
    rospy.init_node("cv_static_preview", disable_rosout=True, disable_signals=True)
    topics = {
        "terrain": ("/terrain_map", PointCloud2),
        "ext": ("/terrain_map_ext", PointCloud2),
        "at_scan": ("/state_estimation_at_scan", Odometry),
        "tare": ("/sensor_coverage_planner/local_path", Route),
        "global": ("/sensor_coverage_planner/global_path", Route),
        "target": ("/cv_preview/target", PointStamped),
        "adev": ("/cv_preview/vehicle_path", Route),
        "twist": ("/cv_preview/hypothetical_twist", TwistStamped),
    }
    subs = [
        rospy.Subscriber(t, c, record, callback_args=k, queue_size=8, buff_size=4194304)
        for k, (t, c) in topics.items()
    ]
    target_pub = rospy.Publisher("/cv_preview/target", PointStamped, queue_size=2)
    subs.append(rospy.Subscriber("/cv_preview/raw_target", PointStamped, gate, queue_size=8))
    tf_pub = rospy.Publisher("/tf", TFMessage, queue_size=2)
    od_pub = rospy.Publisher("/state_estimation", Odometry, queue_size=4)
    pc_pub = rospy.Publisher("/registered_scan", PointCloud2, queue_size=4)
    planner = spawn(
        "planners",
        [
            "roslaunch",
            "--wait",
            "--skip-log-check",
            "--sigint-timeout=3",
            "--sigterm-timeout=2",
            base / "preview.launch",
        ],
    )
    for _ in range(120):
        graph = check_graph()
        if planner.poll() != None:
            raise RuntimeError("see planners.log")
        if (
            all(t in graph["publishers"] for t, c in topics.values())
            and "/cv_preview/raw_target" in graph["publishers"]
        ):
            break
        time.sleep(0.1)
    else:
        raise RuntimeError(str(graph["publishers"]))
    print("planners ready", flush=True)
    start = time.monotonic()
    if mode == "replay":
        trial = ws / "trial01"
        pack = np.load(trial / "samples.npz")
        o = pack["odom"]
        g = np.array(json.load(open(trial / "report.json"))["mean_accel"])
        cache["basis"] = level(Rotation.from_quat(o[:, 5:9]).apply(g).mean(0))
        cache["mount"] = level(g)
        scans = np.split(pack["cloud"], np.cumsum(pack["counts"])[:-1])
        # 延迟首帧，复现雷达初始化时序，验证初始目标被拦截。
        time.sleep(3)
        tick = time.monotonic()
        epoch = time.time()
        for row, scan in zip(o, scans):
            dt = row[0] - o[0, 0]
            time.sleep(max(0, tick + dt - time.monotonic()))
            publish(rospy.Time.from_sec(epoch + dt), row[2:5], row[5:9], scan)
    else:
        params = json.load(open(ws / "trial01/parameters.json"))
        params["user_config_path"] = str(base / "MID360_static.json")
        for k, v in params.items():
            master.setParam("/cv_preview", "/" + k, v)
        accels = deque(maxlen=400)
        imu = rospy.Subscriber(
            "/livox/imu", Imu, lambda m: accels.append(vec(m.linear_acceleration)), queue_size=400
        )
        a = message_filters.Subscriber("/Odometry", Odometry)
        b = message_filters.Subscriber("/cloud_registered", PointCloud2)
        sync = message_filters.TimeSynchronizer([a, b], 20)
        sync.registerCallback(live_pair)
        lio = spawn(
            "lio",
            [ws / "build/devel/lib/fast_lio/fastlio_mapping", "/path:=/cv_preview/fastlio_trace"],
            55,
        )
        driver = spawn(
            "driver",
            [
                Path.home()
                / "caktin_livox_ros_driver2/devel/lib/livox_ros_driver2/livox_ros_driver2_node"
            ],
            50,
        )
        while counts["input"] < 1 and time.monotonic() - start < 15:
            time.sleep(0.1)
        if not counts["input"]:
            raise RuntimeError("no synchronized scans")
        print("live synchronized", flush=True)
        tick = time.monotonic()
        while time.monotonic() - tick < 30:
            if time.monotonic() - cache["last_input"] > 2:
                raise RuntimeError("stream stopped")
            time.sleep(0.1)
    graph = check_graph()
    (out / "graph.json").write_text(json.dumps(graph, indent=2))
    dump()
finally:
    # 先等节点撤销注册，最后关闭 Master，避免遗留进程。
    for p in reversed(procs):
        if p.poll() is None:
            p.send_signal(signal.SIGINT)
        p.wait(timeout=16)
    print("isolated session ended", flush=True)
