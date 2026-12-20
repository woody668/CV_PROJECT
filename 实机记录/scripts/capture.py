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


from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2
import yaml

cloud = []
imu = []
odom = []


def hd(m):
    return (m.header.stamp.to_sec(), time.time(), m.header.seq, m.header.frame_id)


def pose(m):
    p = m.pose.pose.position
    q = m.pose.pose.orientation
    odom.append(
        hd(m)
        + (
            p.x,
            p.y,
            p.z,
            q.x,
            q.y,
            q.z,
            q.w,
            m.child_frame_id,
            m.twist.twist.linear.x,
            m.twist.twist.angular.z,
        )
    )


def scan(m):
    h = hd(m)
    xyz = np.ndarray(
        (m.width * m.height, 3), dtype="<f4", buffer=m.data, strides=(m.point_step, 4)
    ).copy()
    cloud.append(h + (xyz,))


def inert(m):
    a = m.linear_acceleration
    w = m.angular_velocity
    imu.append(hd(m) + (a.x, a.y, a.z, w.x, w.y, w.z))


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
    core = launch("master", ["rosmaster", "--core", "-p", "18437"], 85)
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
    cfg = yaml.safe_load((work.parent / "src_fastlio/config/mid360.yaml").read_text())
    cfg["pcd_save"]["pcd_save_en"] = False
    cfg["publish"].update(path_en=False, scan_bodyframe_pub_en=False)
    params.update(
        cfg,
        point_filter_num=3,
        feature_extract_enable=False,
        max_iteration=3,
        filter_size_surf=0.5,
        filter_size_map=0.5,
        cube_side_length=1000.0,
        runtime_pos_log_enable=False,
    )
    (work / "parameters.json").write_text(json.dumps(params, indent=2))
    for k, v in params.items():
        master.setParam("/cv_static", "/" + k, v)
    rospy.init_node("cv_static", disable_rosout=True, disable_signals=True)
    sub = rospy.Subscriber("/cloud_registered", PointCloud2, scan, queue_size=12, buff_size=4194304)
    so = rospy.Subscriber("/Odometry", Odometry, pose, queue_size=300)
    si = rospy.Subscriber("/livox/imu", Imu, inert, queue_size=500)
    lio = launch("mapping", [str(work.parent / "build/devel/lib/fast_lio/fastlio_mapping")], 70)
    driver = launch(
        "driver",
        [
            str(
                pathlib.Path.home()
                / "caktin_livox_ros_driver2/devel/lib/livox_ros_driver2/livox_ros_driver2_node"
            )
        ],
        62,
    )
    start = time.monotonic()
    while (
        time.monotonic() - start < 22
        and (len(cloud) < 31 or len(odom) < 31)
        and driver.poll() == None
        and lio.poll() == None
    ):
        time.sleep(0.2)
    print(
        "warmup",
        len(imu),
        len(cloud),
        len(odom),
        master.getPublishedTopics("/cv_static", "")[2],
        flush=True,
    )
    if min(len(odom), len(cloud)) < 3:
        raise RuntimeError("mapping output unavailable")
    begin = time.time()
    time.sleep(30)
    end = time.time()
    streams = [[v for v in stream if begin <= v[1] < end] for stream in (odom, cloud, imu)]
    o, c, i = streams
    report = {name: stats(val) for name, val in zip(["odom", "registered", "imu"], streams)}
    print("sampled", report, flush=True)
    report["child"] = o[0][11]
    report["points"] = float(np.mean([len(v[4]) for v in c]))
    report["topics"] = master.getPublishedTopics("/cv_static", "")[2]
    report["common_stamps"] = len({v[0] for v in o} & {v[0] for v in c})
    report["mean_accel"] = np.mean([v[4:7] for v in i], axis=0).tolist()
    report["zero_twist_xz"] = all(v[12] == 0 and v[13] == 0 for v in o)
    (work / "report.json").write_text(json.dumps(report, indent=2))
    np.savez(
        "samples.npz",
        odom=np.array([[v[0], v[1], *v[4:11]] for v in o]),
        cloud=np.concatenate([v[4] for v in c]),
        counts=[len(v[4]) for v in c],
    )
finally:
    for p in reversed(jobs):
        if p.poll() == None:
            p.send_signal(signal.SIGINT)
        try:
            p.wait(timeout=6)
        except sp.TimeoutExpired:
            p.wait(timeout=52)
    print("stopped", flush=True)
