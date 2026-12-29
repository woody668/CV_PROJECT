#!/usr/bin/env python3
"""Arbitrate the local planner's joystick and TARE waypoint inputs."""
import math
import threading
import time

import rospy
from geometry_msgs.msg import PointStamped
from nav_msgs.msg import Odometry, Path
from std_msgs.msg import String
from sensor_msgs.msg import Joy
from robot_control.srv import Control, ControlRequest, ControlResponse


class RobotControl:
    def __init__(self):
        self.timeout = float(rospy.get_param("~timeout", 0.5))
        if not math.isfinite(self.timeout) or self.timeout <= 0:
            raise ValueError("timeout must be positive")
        self.managed = rospy.get_param("~managed", False)
        self.cv = threading.Condition()
        self.require_link = rospy.get_param("~require_chassis", False)
        self.link = ""
        self.link_time = 0.0
        self.start_auto = rospy.get_param("~start_auto", False)
        self.pad_ready = False
        self.team = rospy.get_param("~team_control", False)
        self.team_speed = float(rospy.get_param("~team_speed_fraction", 0.65))
        self.mode = "auto" if self.team and rospy.get_param("~team_start_auto", True) else "standby"
        self.route_stamp = rospy.Time()
        self.team_mode = None
        self.owner = ""
        self.lease_end = 0.0
        self.stationary_since = None
        self.last_odom = self.last_goal = 0.0
        self.odom_stamp = rospy.Time()
        self.pending_resume = None
        self.joy = rospy.Publisher("joy", Joy, queue_size=1)
        self.goal = rospy.Publisher("selected_waypoint", PointStamped, queue_size=1)
        self.mode_status = rospy.Publisher("robot_control/mode", String, queue_size=1, latch=True)
        rospy.Subscriber("state_estimation", Odometry, self.odometry, queue_size=1)
        if self.team:
            self.team_mode = rospy.Publisher("team/mode", String, queue_size=1, latch=True)
            rospy.Subscriber("team/command", Path, self.team_route, queue_size=1)
        elif self.managed:
            rospy.Subscriber("tare_waypoint", PointStamped, self.waypoint, queue_size=1)
        if self.require_link:
            self.permit = rospy.Publisher("chassis/permit", String, queue_size=1)
            rospy.Subscriber("chassis/session", String, self.chassis_session, queue_size=1)
        if rospy.get_param("~local_inputs", False):
            rospy.Subscriber("way_point", PointStamped, self.operator_goal, queue_size=1)
            rospy.Subscriber("joy", Joy, self.gamepad, queue_size=1)
        rospy.Service("robot_control/command", Control, self.command)
        rospy.on_shutdown(self.shutdown)

    def chassis_session(self, msg):
        with self.cv:
            if self.link and self.link != msg.data:
                self.standby()
                self.pad_ready = False
            if self.start_auto and msg.data:
                self.pending_resume = rospy.Time.now()
                self.start_auto = False
            self.link = msg.data
            self.link_time = time.monotonic()

    def operator_goal(self, msg):
        with self.cv:
            if self.mode in ("standby", "navigate") and msg.header.frame_id == "map":
                self.operate(ControlRequest("rviz", "navigate", 0, 0, msg.point.x, msg.point.y))

    def gamepad(self, msg):
        if msg.header.frame_id == "waypoint_tool" or len(msg.axes) < 5:
            return
        with self.cv:
            if msg.axes[2] <= 0 or not self.link or self.owner not in ("", "gamepad"):
                return
            forward, turn = msg.axes[4], msg.axes[3]
            if not forward and not turn:
                self.pad_ready = True
            if not self.pad_ready or not self.owner and not (forward or turn):
                return
            if not self.owner:
                self.operate(ControlRequest("gamepad", "acquire", 0, 0, 0, 0))
                # Input expired during braking. Wait for the next joystick frame.
                return
            self.operate(ControlRequest("gamepad", "drive", forward, turn, 0, 0))

    def output(self, forward=0.0, turn=0.0, hold=False):
        msg = Joy()
        msg.header.stamp = rospy.Time.now()
        # ADEV axis 2 selects autonomy; axis 4 sets its speed fraction.
        msg.axes = [0.0, 0.0, -1.0 if self.mode in ("auto", "navigate") and not hold else 1.0,
                    turn, forward, 1.0, 0.0, 0.0]
        msg.buttons = [0] * 12
        self.joy.publish(msg)

    def standby(self):
        self.mode = "standby"
        self.owner = ""
        self.start_auto = False
        self.pending_resume = None
        self.stationary_since = None
        self.output()
        if self.require_link:
            self.permit.publish("")
        self.cv.notify_all()

    def odometry(self, msg):
        with self.cv:
            if msg.header.stamp <= self.odom_stamp:
                return
            self.odom_stamp = msg.header.stamp
            now = time.monotonic()
            twist = msg.twist.twist
            still = math.hypot(twist.linear.x, twist.linear.y) <= 0.02 and abs(twist.angular.z) <= 0.02
            if not still or now - self.last_odom > 0.4:
                self.stationary_since = None
            if still and self.stationary_since is None:
                self.stationary_since = now
            self.last_odom = now
            if self.owner and self.mode == "standby" and still and now - self.stationary_since >= 0.15:
                self.mode = "manual"
                self.lease_end = now + self.timeout
                self.cv.notify_all()

    def waypoint(self, msg):
        with self.cv:
            if self.pending_resume is not None:
                # Resume only with a new target and pose after replanning.
                if msg.header.stamp <= self.pending_resume:
                    return
                if self.mode == "auto" and (self.odom_stamp <= self.pending_resume
                                             or time.monotonic() - self.last_odom > 0.5):
                    return
                self.mode = "auto"
                self.pending_resume = None
                self.cv.notify_all()
            if self.mode == "auto":
                self.last_goal = time.monotonic()
                self.goal.publish(msg)
                self.output(forward=1.0)

    def team_route(self, path):
        # One stamped look-ahead point means drive, an empty path means hold.
        with self.cv:
            now = rospy.Time.now()
            if self.mode != "auto" or path.header.frame_id != "map":
                return
            if path.header.stamp <= self.route_stamp or not 0 <= (now-path.header.stamp).to_sec() < 2.5:
                return
            self.route_stamp = path.header.stamp
            self.last_goal = time.monotonic()
            if not path.poses or self.last_goal - self.last_odom > 0.5:
                self.output(hold=True)
                return
            target = PointStamped(header=path.header, point=path.poses[0].pose.position)
            self.goal.publish(target)
            self.output(forward=self.team_speed)

    def expire(self):
        now = time.monotonic()
        if self.require_link and self.link and now - self.link_time > 1.0:
            # Suspend output on a link timeout until a fresh target arrives.
            if self.pending_resume is None:
                self.pending_resume = rospy.Time.now()
                self.output(hold=True)
                rospy.logwarn("Chassis session expired. Output suspended.")
            self.link = ""
            self.pad_ready = False
        if self.mode == "manual" and (now >= self.lease_end or now - self.last_odom > 0.5):
            self.standby()
        elif self.team and self.mode == "auto":
            if now - self.last_goal > 2.5 or now - self.last_odom > 0.5:
                self.output(hold=True)
        elif self.mode == "auto":
            gap = now - self.last_odom
            if now - self.last_goal > 5 or gap > (1.2 if self.require_link else 0.5):
                # Stay in automatic mode while waiting for a fresh pose and target.
                if self.pending_resume is None:
                    self.pending_resume = rospy.Time.now()
                    self.output(hold=True)
                    rospy.logwarn("Pose age  %.3f s, target age  %.3f s. Pausing until an update.",
                                  gap, now - self.last_goal)
            elif gap > 0.5 and self.pending_resume is None:
                self.pending_resume = rospy.Time.now()
                self.output(hold=True)
                rospy.logwarn("Pose age  %.3f s. Pausing until an update.", gap)
        elif self.mode == "navigate" and now - self.last_odom > 0.5:
            self.standby()

    def operate(self, req):
        if req.op == "status":
            return ""
        if self.require_link and not self.link and req.op in ("acquire", "navigate", "resume", "drive"):
            return "chassis_offline"
        if not req.session:
            return "session_required"
        if self.owner and req.session != self.owner:
            return "busy"
        if req.op == "acquire":
            if self.mode != "manual":
                self.standby()
                self.owner = req.session
                self.cv.wait_for(lambda: self.mode == "manual" or self.owner != req.session, timeout=4)
                if self.mode != "manual" or self.owner != req.session:
                    if self.owner == req.session:
                        self.standby()
                    return "takeover_failed"
            self.lease_end = time.monotonic() + self.timeout
        elif req.op == "navigate":
            if not all(math.isfinite(v) for v in (req.goal_x, req.goal_y)):
                return "invalid_goal"
            if time.monotonic() - self.last_odom > 0.5:
                return "odometry_unavailable"
            if self.mode not in ("standby", "navigate"):
                return "stop_before_navigation"
            point = PointStamped()
            point.header.stamp = rospy.Time.now()
            point.header.frame_id = "map"
            point.point.x, point.point.y = req.goal_x, req.goal_y
            self.goal.publish(point)
            self.mode = "navigate"
            self.output(forward=1.0)
            self.last_goal = time.monotonic()
        elif req.op == "resume":
            if self.team:
                if time.monotonic() - self.last_odom > 0.5:
                    return "odometry_unavailable"
                self.standby()
                self.mode = "auto"
                self.route_stamp = rospy.Time.now()
                return ""
            if not self.managed or not self.goal.get_num_connections():
                return "managed_planner_required"
            if self.mode == "auto":
                return ""
            if time.monotonic() - self.last_odom > 0.5:
                return "odometry_unavailable"
            self.standby()
            requested_at = rospy.Time.now()
            self.pending_resume = requested_at
            self.cv.wait_for(lambda: self.pending_resume is not requested_at, timeout=5)
            if self.pending_resume is requested_at:
                self.standby()
                return "no_fresh_tare_waypoint"
            if self.mode != "auto":
                return "resume_cancelled"
        elif req.op == "standby":
            self.standby()
        elif req.session != self.owner:
            return "acquire_required"
        elif req.op == "release":
            self.standby()
        elif req.op in ("drive", "stop"):
            if self.mode != "manual":
                return "braking"
            if req.op == "drive" and not all(-1 <= v <= 1 for v in (req.forward, req.turn)):
                return "invalid_axes"
            if req.op == "drive":
                self.output(req.forward, req.turn)
            else:
                self.output()
            self.lease_end = time.monotonic() + self.timeout
        else:
            return "unknown_op"
        return ""

    def command(self, req):
        with self.cv:
            self.expire()
            error = self.operate(req)
            return ControlResponse(not error, error, self.mode, bool(self.owner and self.owner == req.session))

    def shutdown(self):
        with self.cv:
            self.standby()

    def run(self):
        last_mode_pub = 0.0
        while not rospy.is_shutdown():
            with self.cv:
                self.expire()
                if time.monotonic() - last_mode_pub > 0.2:
                    self.mode_status.publish(self.mode)
                    if self.team:
                        self.team_mode.publish(self.mode)
                    last_mode_pub = time.monotonic()
                if self.require_link:
                    enabled = self.mode != "standby" and self.pending_resume is None
                    self.permit.publish(self.link if enabled else "")
                if self.mode == "standby":
                    self.output()
            time.sleep(0.05)


if __name__ == "__main__":
    rospy.init_node("manual_control")
    RobotControl().run()
