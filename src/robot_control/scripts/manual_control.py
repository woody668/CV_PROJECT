#!/usr/bin/env python3
import math
import threading
import time

import rospy
from sensor_msgs.msg import Joy
from robot_control.msg import ManualInput


class ManualControl:
    def __init__(self):
        self.timeout = float(rospy.get_param("~timeout", 0.5))
        if not math.isfinite(self.timeout) or self.timeout <= 0:
            raise ValueError("timeout 必须大于零")
        self.output = rospy.Publisher("joy", Joy, queue_size=1)
        self.lock = threading.Lock()
        self.deadline = None
        self.input = rospy.Subscriber("teleop/input", ManualInput, self.receive, queue_size=1)
        rospy.on_shutdown(self.shutdown)

    def publish(self, forward, turn):
        msg = Joy()
        msg.header.stamp = rospy.Time.now()
        # ADEV axes 2/5 select manual mode and enable obstacle checking.
        msg.axes = [0.0, 0.0, 1.0, turn, forward, 1.0, 0.0, 0.0]
        msg.buttons = [0] * 12
        self.output.publish(msg)

    def receive(self, msg):
        with self.lock:
            if rospy.is_shutdown():
                return
            if not all(-1 <= value <= 1 for value in (msg.forward, msg.turn)):
                self.stop()
                return
            self.publish(msg.forward, msg.turn)
            self.deadline = time.monotonic() + self.timeout if msg.forward or msg.turn else None

    def stop(self):
        self.publish(0.0, 0.0)
        self.deadline = None

    def shutdown(self):
        with self.lock:
            if self.deadline is not None:
                self.stop()

    def run(self):
        while not rospy.is_shutdown():
            with self.lock:
                if self.deadline is not None and time.monotonic() >= self.deadline:
                    self.stop()
            time.sleep(min(0.05, self.timeout / 2))


if __name__ == "__main__":
    rospy.init_node("manual_control")
    ManualControl().run()
