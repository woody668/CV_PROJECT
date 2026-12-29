"""Synchronize field sensors and connect the TARE and ADEV stop interface."""
from collections import deque
from copy import deepcopy
import json
import math
import threading
from time import monotonic, sleep

import message_filters
import numpy as np
import rospy
from geometry_msgs.msg import PointStamped
from nav_msgs.msg import Odometry, Path
from sensor_msgs.msg import Imu, PointCloud2, JointState
from std_msgs.msg import Bool, Int8, String
from tf2_msgs.msg import TFMessage
from robot_control.srv import Control

from aligned_scan import aligned, level, points, quaternion_matrix, vec, xyz
from trial_gate import Gate
from trial_heading import ChassisHeading
from trial_proximity import Proximity


def fresh(msg, limit):
    return 0 <= (rospy.Time.now() - msg.header.stamp).to_sec() < limit


def sensor_mount(yaw, gravity):
    q = [0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2)]
    return quaternion_matrix(q) @ level(gravity)


class Trial:
    def __init__(self, yaw, sensor_x=0., sensor_y=0., *, initial_head_yaw=0.,
                 head_offset_x=0., head_offset_y=0.):
        self.gate = Gate()
        self.yaw = yaw
        self.basis = None
        self.heading = ChassisHeading(sensor_x, sensor_y, initial_head_yaw, head_offset_x, head_offset_y)
        self.proximity = Proximity()
        self.accels = deque(maxlen=400)
        self.head_yaw = None
        self.head_yaw_at = None
        self.tf = rospy.Publisher("/tf", TFMessage, queue_size=2)
        self.odom = rospy.Publisher("/state_estimation", Odometry, queue_size=2)
        self.scan = rospy.Publisher("/registered_scan", PointCloud2, queue_size=2)
        self.terrain_scan = rospy.Publisher("/trial/terrain_scan", PointCloud2, queue_size=2)
        self.target = rospy.Publisher("/tare_waypoint", PointStamped, queue_size=1)
        self.brake = rospy.Publisher("/stop", Int8, queue_size=1, latch=True)
        self.brake_lock = threading.Lock()
        self.last_brake = None
        self.sync_brake()
        self.subs = [
            rospy.Subscriber("/livox/imu", Imu, lambda m: self.accels.append(vec(m.linear_acceleration)),
                             queue_size=400),
            rospy.Subscriber("/chassis/pose_speed", String, self.feedback, queue_size=1),
            rospy.Subscriber("/joint_states", JointState, self.joint_state, queue_size=1),
            rospy.Subscriber("/sensor_coverage_planner/exploration_finish", Bool, self.finish, queue_size=1),
            rospy.Subscriber("/trial/raw_target", PointStamped, self.goal, queue_size=1),
            rospy.Subscriber("/sensor_coverage_planner/local_path", Path, self.local_path, queue_size=1),
            rospy.Subscriber("/path", Path, self.vehicle_path, queue_size=1),
        ]
        for key, topic in (("mode", "/robot_control/mode"), ("session", "/chassis/session")):
            self.subs.append(rospy.Subscriber(topic, String, self.status, callback_args=key, queue_size=1))
        self.scan_inputs = [
            message_filters.Subscriber("/Odometry", Odometry),
            message_filters.Subscriber("/cloud_registered", PointCloud2, buff_size=4194304)]
        self.sync = message_filters.TimeSynchronizer(self.scan_inputs, 20)
        self.sync.registerCallback(self.pair)

    def sync_brake(self):
        # ADEV stop code 2: zero both velocity components on state changes. Only the controller renews permits.
        with self.brake_lock:
            braking = self.gate.braking
            if braking != self.last_brake:
                self.brake.publish(2 if braking else 0)
                self.last_brake = braking

    def pair(self, odom, cloud):
        if len(self.accels) < 300 or not fresh(odom, 1.2) or not cloud.width:
            return
        q = odom.pose.pose.orientation
        q = [q.x, q.y, q.z, q.w]
        if self.basis is None:
            gravity = np.mean(list(self.accels), axis=0)
            self.mount = sensor_mount(self.yaw, gravity)
            self.basis = level(quaternion_matrix(q) @ gravity)
        pos = vec(odom.pose.pose.position)
        raw = xyz(cloud)
        pose, tf, msg, scan = aligned(odom.header.stamp, pos, q, raw, self.basis, self.mount)
        if not np.isfinite(pose).all():
            self.gate.failure = "Invalid pose"
            self.sync_brake()
            return
        # Prefer feedback aligned to the scan timestamp when correcting chassis yaw.
        chassis = self.heading.at(odom.header.stamp.to_sec()) if self.gate.has_feedback(monotonic()) else None
        yaw, shift = None, 0j
        if chassis is not None:
            theta, linear, angular, position = chassis
            if self.head_yaw is not None and self.head_yaw_at is not None and monotonic() - self.head_yaw_at < 1.0:
                # neck_yaw is the measured head-to-base angle.  The lidar yaw
                # comes from FAST-LIO; subtracting the measured joint angle
                # gives the base yaw without fitting a lever from trajectory.
                relative = self.head_yaw
                yaw = math.atan2(math.sin(pose[2] - relative), math.cos(pose[2] - relative))
                error = None
            else:
                try:
                    yaw, relative, error = self.heading.update(pose, theta, position)
                except ValueError as exc:
                    # Keep the old estimator only as a compatibility fallback;
                    # a transient fit inconsistency pauses motion but does not
                    # terminate the exploration process.
                    rospy.logwarn_throttle(1, "Skipping frame after heading error: %s", exc)
                    self.sync_brake()
                    return
            sensor = self.heading.sensor_position(pose[0], pose[1], yaw, relative)
            shift = complex(pose[0], pose[1]) - sensor
        keep, obstacle = self.proximity.inspect(raw - pos, quaternion_matrix(q), self.basis,
                                                self.mount, yaw, shift)
        # Hold only during startup. During motion, keep publishing scans so the local planner can replan around external obstacles.
        # A normal obstacle observation must not terminate the exploration task.
        self.gate.proximity(obstacle if self.gate.started is None else None)
        if obstacle is not None:
            if self.gate.started is None:
                self.sync_brake()
                rospy.logwarn_throttle(2, "startup obstacle %.2f m; waiting for planning", obstacle)
            else:
                rospy.logwarn_throttle(
                    1, "external obstacle %.2f m; publish scan for local replanning", obstacle)
        if chassis is None:
            # Without paired feedback, retain the FAST-LIO pose and report zero velocity.
            msg.twist.twist.linear.x = 0.0
            msg.twist.twist.angular.z = 0.0
            self.tf.publish(tf)
            self.odom.publish(msg)
            self.scan.publish(scan)
            self.terrain_scan.publish(points(scan.header, raw[keep] @ self.basis.T))
            self.sync_brake()
            return
        if error is not None:
            rospy.logwarn_throttle(
                1, "Body displacement vs heading error  %.1f° (diagnostic only)",
                math.degrees(error),
            )
        rospy.loginfo_throttle(1, "Chassis yaw  %.1f°  relative sensor yaw  %.1f°",
                               math.degrees(yaw), math.degrees(relative))
        # ADEV publishes sensor to vehicle with a fixed rotation. Align sensor with the chassis.
        # Store the actual sensor pose in lidar_head and keep the map cloud fixed.
        base = deepcopy(tf.transforms[0])
        tf.transforms[0].child_frame_id = "lidar_head"
        msg.pose.pose.position.x = base.transform.translation.x = sensor.real
        msg.pose.pose.position.y = base.transform.translation.y = sensor.imag
        r = base.transform.rotation
        r.x, r.y, r.z, r.w = 0., 0., math.sin(yaw / 2), math.cos(yaw / 2)
        msg.pose.pose.orientation = r
        tf.transforms.append(base)
        msg.twist.twist.linear.x = linear
        msg.twist.twist.angular.z = angular
        self.tf.publish(tf)
        self.odom.publish(msg)
        self.scan.publish(scan)
        self.terrain_scan.publish(points(scan.header, raw[keep] @ self.basis.T))
        self.sync_brake()

    def status(self, msg, key):
        g = self.gate
        if key == "session":
            if not msg.data:
                g.session_lost(monotonic())
                rospy.logwarn_throttle(2, "chassis link lost; waiting for reconnect")
                self.sync_brake()
                return
            if g.session and g.bound and msg.data != g.bound:
                g.session_restored(msg.data)
                rospy.logwarn("chassis session recovered; waiting for fresh waypoint")
            else:
                g.session = msg.data
        else:
            g.mode = msg.data
            g.mode_at = monotonic()
            if (g.mode == "auto" and g.recovering and g.requested
                    and g.bound and g.bound == g.session):
                g.recovering = False
                g.link_lost_at = None
            if g.mode != "auto":
                self.sync_brake()

    def joint_state(self, msg):
        """Use the head joint directly instead of inferring it from lidar travel."""
        try:
            if "neck_yaw" not in msg.name:
                return
            i = msg.name.index("neck_yaw")
            value = float(msg.position[i])
            if math.isfinite(value):
                self.head_yaw = value
                self.head_yaw_at = monotonic()
        except (ValueError, TypeError, IndexError):
            return

    def feedback(self, msg):
        try:
            state = json.loads(msg.data)
            now = monotonic()
            self.gate.feedback(state.get("twist"), now)
            theta = state["pose"]["theta"]
            if not math.isfinite(theta) or self.gate.linear is None:
                raise ValueError
            self.heading.feedback(rospy.Time.now().to_sec(), theta, self.gate.linear, self.gate.angular)
        except (ValueError, TypeError, AttributeError, KeyError):
            self.gate.failure = "PoseSpeed invalid format"
            self.sync_brake()

    def goal(self, msg):
        if (self.gate.planning and not self.gate.finished and msg.header.frame_id == "map"
                and fresh(msg, 2) and math.isfinite(msg.point.x) and math.isfinite(msg.point.y)):
            # Request a stop before forwarding a new goal and wait for a later path callback.
            self.gate.replanning_hold = True
            self.gate.tare_path_valid = False
            self.gate.adev_path_valid = False
            self.sync_brake()
            self.target.publish(msg)

    def vehicle_path(self, msg):
        """Guard the path that actually drives pathFollower."""
        if self.gate.started is None or self.gate.mode != "auto":
            return
        if not fresh(msg, 0.5) or len(msg.poses) < 2:
            self.gate.bad_path_count += 1
            self.gate.adev_path_valid = False
            self.gate.replanning_hold = True
            self.sync_brake()
            rospy.logwarn_throttle(
                1, "ADEV Stale or short path (%d  points). Waiting for an update.", len(msg.poses))
            return
        self.gate.bad_path_count = 0
        self.gate.adev_path_valid = True
        self.gate.replanning_hold = not (
            self.gate.tare_path_valid and self.gate.adev_path_valid)
        self.sync_brake()

    def local_path(self, msg):
        if self.gate.started is None or self.gate.mode != "auto":
            return
        if not fresh(msg, 1.0) or len(msg.poses) < 2:
            # Share the ADEV pause flag when the TARE route degenerates.
            self.gate.bad_path_count += 1
            self.gate.tare_path_valid = False
            self.gate.replanning_hold = True
            self.sync_brake()
            rospy.logwarn_throttle(
                1, "TARE Stale or short local route (%d  points). Waiting for an update.", len(msg.poses))
            return
        self.gate.bad_path_count = 0
        self.gate.tare_path_valid = True
        self.gate.replanning_hold = not (
            self.gate.tare_path_valid and self.gate.adev_path_valid)
        self.sync_brake()

    def finish(self, msg):
        # TARE initialization publishes a placeholder. Publish exploration state only after the first real plan.
        if msg.data:
            # Stop after  3 consecutive completion messages.
            self.gate.finish_count += 1
            if self.gate.finish_count >= 3:
                self.gate.finished = True
                self.sync_brake()
        else:
            self.gate.finish_count = 0
            self.gate.replanning_hold = True
            self.gate.tare_path_valid = False
            self.gate.adev_path_valid = False
            self.gate.planning = True

    def command(self, op):
        # The ROS server-side resume call waits for a new goal. Keep monitoring shutdown in the main loop.
        def call():
            try:
                reply = rospy.ServiceProxy("/robot_control/command", Control)("trial", op, 0, 0, 0, 0)
                if op == "resume":
                    self.gate.resume_result(reply)
                    if not reply.ok:
                        rospy.logwarn("Requesting autonomous mode: %s", reply.error)
                elif not reply.ok:
                    self.gate.failure = op + ": " + reply.error
            except rospy.ServiceException as exc:
                self.gate.failure = str(exc)
        threading.Thread(target=call, daemon=True).start()

    def stop(self):
        g = self.gate
        g.started = None
        self.sync_brake()
        requested = monotonic()
        self.command("standby")
        g.still_since = None
        # Stop pairing first. Keep velocity and session subscribers for stop verification and avoid publishing to closed TF topics.
        for sub in self.scan_inputs:
            sub.unregister()
        deadline = requested + 3
        while monotonic() < deadline:
            if (g.session and g.session == g.bound and g.mode == "standby"
                    and g.mode_at is not None and g.mode_at > requested and g.stationary(monotonic())):
                return True
            sleep(0.05)
        return False
