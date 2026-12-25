"""配对实机传感器数据，接入 TARE 和 ADEV 的停车接口。"""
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
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu, PointCloud2
from std_msgs.msg import Bool, Int8, String
from tf2_msgs.msg import TFMessage
from robot_control.srv import Control

from aligned_scan import aligned, level, points, quaternion_matrix, vec, xyz
from trial_gate import Gate
from trial_heading import ChassisHeading, MAX_DIRECTION_ERROR
from trial_proximity import BODY_RADIUS, Proximity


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
            rospy.Subscriber("/sensor_coverage_planner/exploration_finish", Bool, self.finish, queue_size=1),
            rospy.Subscriber("/trial/raw_target", PointStamped, self.goal, queue_size=1),
        ]
        for key, topic in (("mode", "/robot_control/mode"), ("session", "/chassis/session")):
            self.subs.append(rospy.Subscriber(topic, String, self.status, callback_args=key, queue_size=1))
        self.scan_inputs = [
            message_filters.Subscriber("/Odometry", Odometry),
            message_filters.Subscriber("/cloud_registered", PointCloud2, buff_size=4194304)]
        self.sync = message_filters.TimeSynchronizer(self.scan_inputs, 20)
        self.sync.registerCallback(self.pair)

    def sync_brake(self):
        # ADEV 的 2 同时清零线速度和角速度。只发状态变化，不续发控制器的许可。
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
            self.gate.failure = "定位无效"
            self.sync_brake()
            return
        # 底盘反馈缺失时仍检查原始近障，停止发布运动用的位姿。
        chassis = self.heading.at(odom.header.stamp.to_sec()) if self.gate.has_feedback(monotonic()) else None
        yaw, shift = None, 0j
        if chassis is not None:
            theta, linear, angular, position = chassis
            try:
                yaw, relative, error = self.heading.update(pose, theta, position)
            except ValueError as exc:
                self.gate.failure = str(exc)
                self.sync_brake()
                return
            sensor = self.heading.sensor_position(pose[0], pose[1], yaw, relative)
            shift = complex(pose[0], pose[1]) - sensor
        keep, obstacle = self.proximity.inspect(raw - pos, quaternion_matrix(q), self.basis,
                                                self.mount, yaw, shift)
        self.gate.proximity(obstacle)
        if obstacle is not None:
            self.sync_brake()
            if self.gate.started is None:
                rospy.logwarn_throttle(2, "起步区近障 %.2f m，保持停车等待清空", obstacle)
            elif obstacle >= BODY_RADIUS:
                self.gate.failure = "近处障碍距雷达 %.2f m，停车" % obstacle
                return
            else:
                rospy.logwarn_throttle(1, "未识别的近场点 %.2f m，暂停并保留未知点", obstacle)
        if chassis is None or (self.gate.proximity_hold and not self.gate.requested):
            return
        if error is not None:
            rospy.loginfo("车体中心轨迹方向误差 %.1f°", math.degrees(error))
        rospy.loginfo_throttle(1, "底盘航向 %.1f°  雷达相对偏角 %.1f°",
                               math.degrees(yaw), math.degrees(relative))
        if error is not None and abs(error) > MAX_DIRECTION_ERROR:
            self.gate.failure = "行驶方向与底盘航向相差 %.1f°" % math.degrees(error)
            self.sync_brake()
            return
        # ADEV 固定发布 sensor → vehicle；sensor 必须与底盘同向。
        # 实际雷达姿态单独保存在 lidar_head，地图点云保持原位。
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
            g.session = msg.data
            if g.bound and g.session != g.bound:
                g.failure = "底盘会话中断或变更"
                self.sync_brake()
        else:
            g.mode = msg.data
            g.mode_at = monotonic()
            if g.mode != "auto":
                self.sync_brake()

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
            self.gate.failure = "PoseSpeed 格式错误"
            self.sync_brake()

    def goal(self, msg):
        if (self.gate.planning and not self.gate.finished and msg.header.frame_id == "map"
                and fresh(msg, 2) and math.isfinite(msg.point.x) and math.isfinite(msg.point.y)):
            self.target.publish(msg)

    def finish(self, msg):
        # TARE 初始化只发占位目标。完成第一次正式规划后才发布探索状态。
        if msg.data:
            self.gate.finished = True
            self.sync_brake()
        else:
            self.gate.planning = True

    def command(self, op):
        # ROS 服务端的 resume 会等待新目标，期间主循环仍需监视退出信号。
        def call():
            try:
                reply = rospy.ServiceProxy("/robot_control/command", Control)("trial", op, 0, 0, 0, 0)
                if op == "resume":
                    self.gate.resume_result(reply)
                    if not reply.ok:
                        rospy.logwarn("请求自主模式：%s", reply.error)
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
        # 先停止配对，保留会话和速度订阅用于停车复核，避免退出时向已关闭的 TF 话题发布。
        for sub in self.scan_inputs:
            sub.unregister()
        deadline = requested + 3
        while monotonic() < deadline:
            if (g.session and g.session == g.bound and g.mode == "standby"
                    and g.mode_at is not None and g.mode_at > requested and g.stationary(monotonic())):
                return True
            sleep(0.05)
        return False
