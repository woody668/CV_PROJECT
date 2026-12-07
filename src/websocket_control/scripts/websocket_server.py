#!/usr/bin/env python3
import asyncio
import json
import math
import time

import rospy
import websockets
from nav_msgs.msg import Odometry
from robot_control.msg import ManualInput


class TeleopServer:
    def __init__(self):
        self.input = rospy.Publisher("teleop/input", ManualInput, queue_size=1)
        self.odom = None
        self.subscription = rospy.Subscriber("state_estimation", Odometry, self.on_odom, queue_size=1)
        self.owner = None
        self.deadline = 0.0
        self.timeout = float(rospy.get_param("~timeout", 0.5))
        if not math.isfinite(self.timeout) or self.timeout <= 0:
            raise ValueError("timeout 必须大于零")

    def on_odom(self, msg):
        pose = msg.pose.pose
        q = pose.orientation
        self.odom = (time.monotonic(), {
            "stamp": msg.header.stamp.to_sec(), "frame": msg.header.frame_id,
            "x": pose.position.x, "y": pose.position.y, "z": pose.position.z,
            "yaw_rad": math.atan2(2 * (q.w*q.z + q.x*q.y), 1 - 2 * (q.y*q.y + q.z*q.z)),
            "linear_mps": msg.twist.twist.linear.x, "angular_radps": msg.twist.twist.angular.z,
        })

    def release(self):
        self.input.publish(ManualInput(0.0, 0.0))
        self.owner = None

    def expire(self):
        if self.owner is not None and time.monotonic() >= self.deadline:
            self.release()

    def command(self, client, message):
        self.expire()
        op = message.get("op") if isinstance(message, dict) else None
        if op == "status":
            return
        if op == "acquire":
            if self.owner is not None and self.owner is not client:
                raise ValueError("busy")
            if not self.input.get_num_connections():
                raise ValueError("controller_offline")
            if self.owner is None:
                self.input.publish(ManualInput(0.0, 0.0))
            self.owner = client
        elif self.owner is not client:
            raise ValueError("acquire_required")
        elif op == "drive":
            axes = [message.get(key) for key in ("forward", "turn")]
            if not all(type(v) in (int, float) and -1 <= v <= 1 for v in axes):
                raise ValueError("invalid_axes")
            if not self.input.get_num_connections():
                self.release()
                raise ValueError("controller_offline")
            self.input.publish(ManualInput(*axes))
        elif op == "stop":
            self.input.publish(ManualInput(0.0, 0.0))
        elif op == "release":
            self.release()
            return
        else:
            raise ValueError("unknown_op")
        self.deadline = time.monotonic() + self.timeout

    async def handle(self, client, path):
        try:
            async for frame in client:
                try:
                    self.command(client, json.loads(frame))
                    reply = {"ok": True}
                except (ValueError, RecursionError) as error:
                    reply = {"ok": False, "error": str(error)}
                odom = self.odom
                reply["owner"] = self.owner is client
                reply["odom"] = dict(odom[1], age_s=time.monotonic()-odom[0]) if odom else None
                await client.send(json.dumps(reply))
        except websockets.exceptions.ConnectionClosed:
            pass
        finally:
            if self.owner is client:
                self.release()

    async def run(self):
        host = rospy.get_param("~host", "127.0.0.1")
        port = int(rospy.get_param("~port", 8765))
        async with websockets.serve(self.handle, host, port, origins=[None], max_size=2048):
            rospy.loginfo("WebSocket 已监听 ws://%s:%s", host, port)
            while not rospy.is_shutdown():
                self.expire()
                await asyncio.sleep(min(0.05, self.timeout/2))


if __name__ == "__main__":
    rospy.init_node("websocket_control")
    asyncio.run(TeleopServer().run())
