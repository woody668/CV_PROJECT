import os, time, signal, json, subprocess as sp, xmlrpc.client, struct, pathlib
import numpy as np
import rospy
from sensor_msgs.msg import Imu

work = pathlib.Path.cwd()
uri = os.environ["ROS_MASTER_URI"]
master = xmlrpc.client.ServerProxy(uri)
jobs = []


def launch(name, args, limit):
    log = open(name + ".log", "xb")
    p = sp.Popen(
        ["timeout", "-k", "4", "-s", "INT", str(limit)] + args, stdout=log, stderr=sp.STDOUT
    )
    jobs.append(p)
    return p


cloud = []
imu = []
hist = np.zeros((600, 600), dtype=np.uint32)
dtype = np.dtype(
    [
        ("t", "<u4"),
        ("x", "<f4"),
        ("y", "<f4"),
        ("z", "<f4"),
        ("r", "u1"),
        ("tag", "u1"),
        ("line", "u1"),
    ]
)


def scan(m):
    now = time.time()
    buf = m._buff
    seq, sec, ns, k = struct.unpack_from("<IIII", buf)
    frame = buf[16 : 16 + k].decode()
    base, count = struct.unpack_from("<QI", buf, 16 + k)
    a = np.frombuffer(buf, dtype, offset=16 + k + 20)
    assert len(a) == count
    x, y, z = a["x"], a["y"], a["z"]
    d = np.sqrt(x * x + y * y + z * z)
    valid = np.isfinite(d) & (d > 0.10)
    if len(cloud) % 1 == 0:
        view = valid & (abs(x) < 6) & (abs(y) < 6) & (abs(z) < 0.8) & (d > 0.22)
        np.add.at(
            hist,
            (
                (300 - x[view] * 50).astype(int).clip(0, 599),
                (300 - y[view] * 50).astype(int).clip(0, 599),
            ),
            1,
        )
    cloud.append(
        (
            sec + ns * 1e-9,
            now,
            seq,
            frame,
            count,
            int(valid.sum()),
            float(np.median(d[valid])) if valid.any() else 0,
            int(a["t"].max()) * 1e-6 if count else 0,
        )
    )


def inert(m):
    a = m.linear_acceleration
    w = m.angular_velocity
    imu.append(
        (
            m.header.stamp.to_sec(),
            time.time(),
            m.header.seq,
            m.header.frame_id,
            a.x,
            a.y,
            a.z,
            w.x,
            w.y,
            w.z,
        )
    )


def stats(stream):
    if len(stream) < 2:
        return dict(n=len(stream))
    t = np.array([v[0] for v in stream])
    u = np.array([v[1] for v in stream])
    s = np.array([v[2] for v in stream])
    return dict(
        n=len(stream),
        frame=stream[-1][3],
        hz=round((len(t) - 1) / (t[-1] - t[0]), 3),
        wallHz=round((len(t) - 1) / (u[-1] - u[0]), 3),
        maxgap_ms=round(1000 * np.diff(t).max(), 3),
        noninc=int((np.diff(t) <= 0).sum()),
        seq_gaps=int((np.diff(s) != 1).sum()),
        median_age_s=round(np.median(u - t), 5),
    )


try:
    core = launch("master", ["rosmaster", "--core", "-p", "18437"], 55)
    for _ in range(60):
        if core.poll() != None:
            raise RuntimeError("master startup failed")
        try:
            if master.getPid("/cv_static")[0] == 1:
                break
        except OSError:
            time.sleep(0.1)
    else:
        raise RuntimeError("no master")
    params = dict(
        xfer_format=1,
        multi_topic=0,
        data_src=0,
        publish_freq=10.0,
        output_data_type=0,
        frame_id="livox_frame",
        enable_lidar_bag=False,
        enable_imu_bag=False,
        user_config_path=str(work / "MID360_static.json"),
    )
    for k, v in params.items():
        master.setParam("/cv_static", "/" + k, v)
    rospy.init_node("cv_static", disable_rosout=True, disable_signals=True)
    sub = rospy.Subscriber("/livox/lidar", rospy.AnyMsg, scan, queue_size=8, buff_size=4194304)
    si = rospy.Subscriber("/livox/imu", Imu, inert, queue_size=500)
    driver = launch(
        "driver",
        [
            str(
                pathlib.Path.home()
                / "caktin_livox_ros_driver2/devel/lib/livox_ros_driver2/livox_ros_driver2_node"
            )
        ],
        40,
    )
    start = time.monotonic()
    while (
        time.monotonic() - start < 16
        and (len(cloud) < 6 or len(imu) < 25)
        and driver.poll() == None
    ):
        time.sleep(0.2)
    print(
        "streams", len(cloud), len(imu), master.getPublishedTopics("/cv_static", "")[2], flush=True
    )
    if driver.poll() == None and (cloud or imu):
        begin = time.time()
        time.sleep(12)
        end = time.time()
        c = [v for v in cloud if begin <= v[1] < end]
        i = [v for v in imu if begin <= v[1] < end]
        report = dict(
            lidar=stats(c), imu=stats(i), topics=master.getPublishedTopics("/cv_static", "")[2]
        )
        if c:
            a = np.array([v[4:] for v in c])
            report.update(
                points_mean=a[:, 0].mean(),
                points_min=a[:, 0].min(),
                points_max=a[:, 0].max(),
                valid_fraction=a[:, 1].sum() / a[:, 0].sum(),
                median_range=float(np.median(a[:, 2])),
                median_span_ms=float(np.median(a[:, 3])),
            )
            np.save("xy_hist.npy", hist)
        if i:
            b = np.array([v[4:] for v in i])
            report.update(
                mean_imu=b.mean(0).tolist(),
                std_imu=b.std(0).tolist(),
                accel_norm=float(np.linalg.norm(b[:, :3].mean(0))),
                gyro_mean_norm=float(np.linalg.norm(b[:, 3:].mean(0))),
            )
        if i and c:
            dt = np.min(
                np.abs(np.subtract.outer([v[0] for v in c[1:-1]], [v[0] for v in i])), axis=1
            )
            report.update(nearest_imu_ms_p95=float(np.percentile(dt, 95) * 1000))
        print(json.dumps(report), flush=True)
        (work / "summary.json").write_text(json.dumps(report, indent=2))
finally:
    for p in reversed(jobs):
        if p.poll() == None:
            p.send_signal(signal.SIGINT)
        try:
            p.wait(timeout=6)
        except sp.TimeoutExpired:
            p.wait(timeout=52)
    print("stopped", flush=True)
