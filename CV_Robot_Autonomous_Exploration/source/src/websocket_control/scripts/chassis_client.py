#!/usr/bin/env python3
import asyncio
import json
import math
import time
import uuid

import rospy
import websockets
from geometry_msgs.msg import TwistStamped
from std_msgs.msg import Int8, String

from woosh_chassis.protocol import Client, number


class ChassisBridge:
    def __init__(self):
        self.url = rospy.get_param("~url")
        self.linear = rospy.get_param("~linear_limit")
        self.angular = rospy.get_param("~angular_limit")
        if not all(math.isfinite(v) and v > 0 for v in (self.linear, self.angular)):
            raise ValueError("Chassis limits must be finite and positive")
        self.command = None
        self.permit = ("", 0)
        self.enabled_since = 0
        stop_topic = rospy.get_param("~stop_topic", "")
        self.stopped = bool(stop_topic)
        self.link = rospy.Publisher("chassis/session", String, queue_size=1, latch=True)
        self.feedback = rospy.Publisher("chassis/pose_speed", String, queue_size=1)
        rospy.Subscriber("cmd_vel", TwistStamped, self.velocity, queue_size=1)
        rospy.Subscriber("chassis/permit", String, self.permission, queue_size=1)
        if stop_topic:
            rospy.Subscriber(stop_topic, Int8, self.brake, queue_size=1)

    def brake(self, msg):
        # Share the stop signal with ADEV. Require a fresh command after every stop.
        if self.stopped and not msg.data:
            self.enabled_since = time.monotonic()
        self.stopped = bool(msg.data)

    def velocity(self, msg):
        self.command = (time.monotonic(), msg)

    def permission(self, msg):
        now = time.monotonic()
        if self.permit[0] != msg.data or now - self.permit[1] > 0.4:
            self.enabled_since = now
        self.permit = (msg.data, now)

    def speed(self, session):
        now = time.monotonic()
        command = self.command
        if self.stopped or self.permit[0] != session or now - self.permit[1] > 0.4 or not command:
            return 0.0, 0.0
        received, msg = command
        age = (rospy.Time.now() - msg.header.stamp).to_sec()
        if received <= self.enabled_since or now - received > 0.3 or not 0 <= age <= 0.3:
            return 0.0, 0.0
        linear, angular = number(msg.twist.linear.x), number(msg.twist.angular.z)
        return max(-self.linear, min(self.linear, linear)), max(-self.angular, min(self.angular, angular))

    async def run(self):
        while not rospy.is_shutdown():
            try:
                async with Client(self.url) as client:
                    await client.twist(0, 0)
                    session = uuid.uuid4().hex
                    try:
                        while not rospy.is_shutdown():
                            state = await client.feedback()
                            self.feedback.publish(json.dumps(state, allow_nan=False))
                            self.link.publish(session)
                            await client.twist(*self.speed(session))
                            await asyncio.sleep(0.025)
                    finally:
                        if not client.socket.closed:
                            await client.twist(0, 0)
            except (OSError, ValueError, TypeError, KeyError, asyncio.TimeoutError,
                    websockets.exceptions.WebSocketException) as error:
                if not rospy.is_shutdown():
                    self.link.publish("")
                    rospy.logwarn_throttle(
                        5, "Chassis WebSocket request failed (%s): %r",
                        type(error).__name__, error,
                    )
                    await asyncio.sleep(0.35)


if __name__ == "__main__":
    rospy.init_node("chassis_client")
    asyncio.run(ChassisBridge().run())
