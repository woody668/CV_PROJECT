#!/usr/bin/env python3
import asyncio
import json
import math
import time
import uuid

import rospy
import websockets
from nav_msgs.msg import Odometry
from robot_control.srv import Control


class TeleopServer:
    def __init__(self):
        self.odom = None
        self.subscription = rospy.Subscriber("state_estimation", Odometry, self.on_odom, queue_size=1)

    def on_odom(self, msg):
        pose = msg.pose.pose
        q = pose.orientation
        self.odom = (time.monotonic(), {
            "stamp": msg.header.stamp.to_sec(), "frame": msg.header.frame_id,
            "x": pose.position.x, "y": pose.position.y, "z": pose.position.z,
            "yaw_rad": math.atan2(2 * (q.w*q.z + q.x*q.y), 1 - 2 * (q.y*q.y + q.z*q.z)),
            "linear_mps": msg.twist.twist.linear.x, "angular_radps": msg.twist.twist.angular.z,
        })

    async def rpc(self, session, op, forward=0.0, turn=0.0, goal_x=0.0, goal_y=0.0):
        def call():
            proxy = rospy.ServiceProxy("robot_control/command", Control)
            return proxy(session, op, forward, turn, goal_x, goal_y)
        result = await asyncio.get_running_loop().run_in_executor(None, call)
        reply = {"ok": result.ok, "mode": result.mode, "owner": result.owner}
        if result.error:
            reply["error"] = result.error
        return reply

    async def handle(self, client, path):
        session = uuid.uuid4().hex
        try:
            async for frame in client:
                try:
                    message = json.loads(frame)
                    if not isinstance(message, dict) or not isinstance(message.get("op"), str):
                        raise ValueError("invalid_request")
                    axes = (
                        [message.get(key) for key in ("forward", "turn")]
                        if message["op"] == "drive"
                        else [0, 0]
                    )
                    coordinates = (message.get("x", 0.0), message.get("y", 0.0))
                    valid_axes = all(
                        type(value) in (int, float) and -1 <= value <= 1
                        for value in axes
                    )
                    valid_coordinates = all(
                        type(value) in (int, float) and math.isfinite(value)
                        for value in coordinates
                    )
                    if not valid_axes or not valid_coordinates:
                        raise ValueError("invalid_axes")
                    reply = await self.rpc(
                        session,
                        message["op"],
                        *axes,
                        message.get("x", 0.0),
                        message.get("y", 0.0),
                    )
                except (ValueError, RecursionError) as error:
                    reply = await self.rpc(session, "status")
                    reply.update(ok=False, error=str(error))
                odom = self.odom
                reply["odom"] = (
                    dict(odom[1], age_s=time.monotonic() - odom[0]) if odom else None
                )
                await client.send(json.dumps(reply))
        except websockets.exceptions.ConnectionClosed:
            pass
        except (rospy.ServiceException, rospy.ROSException):
            await client.close(code=1011, reason="controller_offline")
        finally:
            try:
                await self.rpc(session, "release")
            except (rospy.ServiceException, rospy.ROSException):
                pass

    async def run(self):
        host = rospy.get_param("~host", "127.0.0.1")
        port = int(rospy.get_param("~port", 8765))
        async with websockets.serve(self.handle, host, port, origins=[None], max_size=2048):
            rospy.loginfo("WebSocket listening on ws://%s:%s", host, port)
            while not rospy.is_shutdown():
                await asyncio.sleep(0.1)


if __name__ == "__main__":
    rospy.init_node("websocket_control")
    asyncio.run(TeleopServer().run())
