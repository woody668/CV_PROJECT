"""Garage regression with simulated poses and field synchronization, planning, control and stop logic."""
from collections import deque
from copy import deepcopy
import json
import math
from pathlib import Path
import sys
from time import monotonic

import numpy as np
import rospy
from nav_msgs.msg import Odometry, Path as Route
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import String, Int8
from tf2_msgs.msg import TFMessage

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
import trial
from aligned_scan import level, matrix_quaternion, points, xyz
from trial_heading import wrap
from trial_ros import Trial

INITIAL_HEAD = math.radians(15)


def turn(angle):
    c, s = math.cos(angle), math.sin(angle)
    return np.array([[c, -s, 0.], [s, c, 0.], [0., 0., 1.]])


def yaw(q):
    return math.atan2(2 * (q.w*q.z + q.x*q.y), 1 - 2 * (q.y*q.y + q.z*q.z))


class Garage:
    def __init__(self, profile):
        self.cancel = False
        self.profile = profile
        self.lever = 0.08
        self.node = Trial(0, 0.17, 0, initial_head_yaw=INITIAL_HEAD, head_offset_x=self.lever)
        # Simulate pivot translation for every case. The profiles returns and wall also include body returns and a fixed tilt.
        gravity = np.array([0., 0., 1.])
        self.obstructed_scans = 0
        self.wall_time = self.wall_speed = self.stop_delay = None
        self.previous_scan = self.drop_at = None
        self.scan_gap = 0.
        self.paused = self.recovered = False
        self.moved_before_auto = False
        self.saw_hold = False
        if profile != "lever":
            gravity = np.array([.24725348, -.04217513, -.96803253])
            data = json.loads((trial.HERE / "mid360_returns.json").read_text())
            self.body = (np.array(data["cells"]) * data["grid_m"]) @ level(gravity).T
        if profile == "wall":
            record = trial.ROOT.parent / "results/real_robot/incident_20261224_202746/telemetry.json"
            # Construct the wall from the recorded initial clearance without replaying raw points.
            distance = json.loads(record.read_text(encoding="utf-8"))["samples"][0][1]
            self.wall = np.array([[distance, y, z] for y in np.arange(-.4, .41, .02)
                                  for z in (-1., -.6, -.2)])
        self.mount = level(gravity)
        self.node.accels.extend([gravity * 9.81] * 300)
        self.poses = deque(maxlen=300)
        self.motion, self.paths, self.errors, self.stops = [], [], [], []
        self.offset_errors = []
        self.start = None
        self.odom = rospy.Publisher("/Odometry", Odometry, queue_size=2)
        self.cloud = rospy.Publisher("/cloud_registered", PointCloud2, queue_size=2)
        self.scan_sub = rospy.Subscriber("/sim/scan", PointCloud2, self.scan, queue_size=2)
        self.subs = [
            rospy.Subscriber("/sim/odom", Odometry, self.poses.append, queue_size=30),
            rospy.Subscriber("/tf", TFMessage, self.heading, queue_size=10),
            rospy.Subscriber("/chassis/pose_speed", String, self.feedback, queue_size=10),
            rospy.Subscriber("/path", Route, self.path, queue_size=10),
            rospy.Subscriber("/stop", Int8, self.stop, queue_size=10),
        ]

    def scan(self, cloud):
        if not self.poses:
            return
        now = monotonic()
        if self.profile == "gap" and self.elapsed() >= 8:
            # The controller uses wall time. Pause pose and cloud updates while keeping the chassis online.
            if self.drop_at is None:
                self.drop_at = self.previous_scan
            if now - self.drop_at < .65:
                return
        if self.previous_scan is not None and self.node.gate.started is not None:
            self.scan_gap = max(self.scan_gap, now - self.previous_scan)
        self.previous_scan = now
        odom = deepcopy(self.nearest(cloud.header.stamp))
        odom.header.stamp = cloud.header.stamp
        q = odom.pose.pose.orientation
        base = yaw(q)
        angle = base + INITIAL_HEAD + 0.6 * math.sin(self.elapsed() * 0.8)
        p = odom.pose.pose.position
        if self.profile != "lever":
            # Keep body returns in the chassis frame and scene points in the world frame. Add an obstacle for the first 5 frames.
            body = self.body
            if self.obstructed_scans < 5:
                body = np.vstack((body, [[.6, y, -.3] for y in (-.1, 0., .1)]))
                self.obstructed_scans += 1
            extra = body @ turn(base).T + [p.x, p.y, p.z]
        p.x += self.lever * (math.cos(angle) - math.cos(base))
        p.y += self.lever * (math.sin(angle) - math.sin(base))
        if self.profile == "wall" and self.elapsed() >= 30:
            if self.wall_time is None:
                self.wall_time = self.elapsed()
                self.wall_speed = odom.twist.twist.linear.x
                self.wall = self.wall @ turn(base).T + [p.x, p.y, p.z]
            extra = np.vstack((extra, self.wall))
        if self.profile != "lever":
            cloud = points(cloud.header, np.vstack((xyz(cloud), extra)))
        q.x, q.y, q.z, q.w = matrix_quaternion(turn(angle) @ self.mount)
        self.odom.publish(odom)
        self.cloud.publish(cloud)

    def nearest(self, stamp):
        return min(tuple(self.poses), key=lambda msg: abs((msg.header.stamp - stamp).to_sec()))

    def elapsed(self):
        if self.start is None:
            self.start = self.node.gate.started
        return rospy.get_time() - self.start if self.start is not None else 0

    def heading(self, msg):
        for tf in msg.transforms:
            if tf.child_frame_id == "sensor" and self.poses and self.elapsed() > 0:
                truth = self.nearest(tf.header.stamp).pose.pose
                self.errors.append(abs(math.degrees(wrap(yaw(truth.orientation) - yaw(tf.transform.rotation)))))
                p = tf.transform.translation
                self.offset_errors.append(math.hypot(p.x-truth.position.x, p.y-truth.position.y))

    def feedback(self, msg):
        twist = json.loads(msg.data)["twist"]
        moving = abs(twist["linear"]) > .01 or abs(twist["angular"]) > .02
        if self.node.gate.started is not None:
            self.motion.append((self.elapsed(), twist["linear"], twist["angular"]))
            if self.drop_at and monotonic() - self.drop_at > .5:
                self.paused |= not moving
                self.recovered |= self.paused and moving
        elif self.start is None and moving:
            self.moved_before_auto = True
        if self.wall_time is not None and not moving and self.stop_delay is None:
            self.stop_delay = self.elapsed() - self.wall_time

    def path(self, msg):
        if self.node.gate.started is not None:
            self.paths.append(len(msg.poses))

    def stop(self, msg):
        self.stops.append((round(self.elapsed(), 3), msg.data))

    def check(self):
        self.saw_hold |= self.node.gate.proximity_hold and self.node.gate.started is None
        if rospy.is_shutdown():
            raise RuntimeError("Simulator stopped")

    def report(self, reason, elapsed, stopped):
        linear = turning = distance = rotation = longest = max_gap = 0.
        first = None
        last = 0.
        for (t, v, w), (end, _, _) in zip(self.motion, self.motion[1:]):
            dt = end - t
            max_gap = max(max_gap, dt)
            if dt > .5:
                continue
            if abs(v) > .01 or abs(w) > .02:
                if first is None:
                    first = t
                longest = max(longest, t - last)
                last = end
            linear += dt * (abs(v) > .01)
            turning += dt * (abs(w) > .02)
            distance += dt * abs(v)
            rotation += dt * abs(w)
        return dict(reason=reason, stopped=stopped, duration_s=elapsed, first_motion_s=first,
                    longest_still_s=max(longest, elapsed - last), distance_m=distance,
                    linear_s=linear, turning_s=turning, turned_rad=rotation,
                    peak_yaw_rate=max((abs(w) for _, _, w in self.motion), default=0.),
                    peak_speed=max((abs(v) for _, v, _ in self.motion), default=0.),
                    peak_heading_error_deg=max(self.errors, default=None),
                    peak_position_error_m=max(self.offset_errors, default=None),
                    initial_head_deg=math.degrees(INITIAL_HEAD), head_lever_m=self.lever,
                    profile=self.profile, max_feedback_gap_s=max_gap,
                    obstructed_scans=self.obstructed_scans, startup_hold=self.saw_hold,
                    max_scan_wall_gap_s=self.scan_gap, gap_pause=self.paused, gap_resume=self.recovered,
                    moved_before_auto=self.moved_before_auto, wall_at_s=self.wall_time,
                    wall_speed_m_s=self.wall_speed, wall_to_still_s=self.stop_delay,
                    paths=len(self.paths), single_points=self.paths.count(1), brake_events=self.stops)


if __name__ == "__main__":
    output, seconds, profile = sys.argv[1:4]
    rospy.init_node("garage_trial")
    if (not rospy.get_param("/use_sim_time", False)
            or rospy.get_param("/chassis_client/url") != "ws://127.0.0.1:18870/"):
        raise RuntimeError("This entry point requires the local simulator")
    test = Garage(profile)
    try:
        reason = trial.supervise(test, test.node, float(seconds), clock=rospy.get_time)
    except RuntimeError as exc:
        reason = str(exc)
    finally:
        elapsed = test.elapsed()
        # Preserve the response observed during the timed run before shutdown.
        # A stationary feedback caused by the final stop command must not count.
        observed_wall_stop_delay = test.stop_delay
        stopped = test.node.stop()
        test.scan_sub.unregister()
        if profile == "wall":
            test.stop_delay = observed_wall_stop_delay
    result = test.report(reason, elapsed, stopped)
    result["mount_estimate"] = test.node.heading.mount_report()
    result["angular_limit"] = rospy.get_param("/chassis_client/angular_limit")
    result["start_y"] = rospy.get_param("/vehicleSimulator/vehicleY")
    # The following Garage criteria apply to regression only and do not control the robot.
    expected = reason == "time limit reached"
    if profile == "gap":
        expected &= test.paused and test.recovered
    if profile == "wall":
        budget = float(seconds)
        expected = (budget >= 30.5
                    and test.wall_time is not None
                    and 30.0 <= test.wall_time < budget
                    and test.wall_speed is not None
                    and abs(test.wall_speed) > .01
                    and test.stop_delay is not None
                    and 0.0 <= test.stop_delay < .5)
    result["passed"] = bool(stopped and expected and result["distance_m"] > .1
                            and not test.moved_before_auto and (profile == "lever" or test.saw_hold)
                            and result["longest_still_s"] < 5 and result["paths"]
                            and result["max_feedback_gap_s"] < .5
                            and result["peak_speed"] <= .10001
                            and result["peak_yaw_rate"] <= result["angular_limit"] + .00001
                            and test.errors and max(test.errors) < 5
                            and max(test.offset_errors) < .02)
    print(json.dumps(result, ensure_ascii=False))
    Path(output).write_text(json.dumps(result, ensure_ascii=False, indent=2) + "\n")
    rospy.signal_shutdown("Simulation records saved")
    if not result["passed"]:
        sys.exit(1)
