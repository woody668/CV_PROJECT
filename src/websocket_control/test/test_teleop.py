#!/usr/bin/env python3
import asyncio
import json
import time
import unittest
from collections import deque

import rospy
import rostest
import websockets
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Joy
from robot_control.msg import ManualInput


class TeleopTest(unittest.TestCase):
    async def until(self, predicate):
        end = time.monotonic() + 5
        while not predicate():
            self.assertLess(time.monotonic(), end, "等待 ROS 消息超时")
            await asyncio.sleep(0.02)

    def test_manual_watchdog_without_bridge_commands(self):
        async def check():
            messages = deque(maxlen=20)
            joy = rospy.Subscriber("/joy", Joy, lambda m: messages.append(m), queue_size=10)
            input_pub = rospy.Publisher("/teleop/input", ManualInput, queue_size=1)
            try:
                await self.until(lambda: joy.get_num_connections() and input_pub.get_num_connections())
                input_pub.publish(ManualInput(0.25, 0))
                await self.until(lambda: messages and messages[-1].axes[4] == 0.25)
                await self.until(lambda: messages[-1].axes[4] == 0)
            finally:
                joy.unregister()
                input_pub.unregister()
        asyncio.run(check())

    def test_control_and_feedback(self):
        asyncio.run(self.exercise())

    async def exercise(self):
        received = deque(maxlen=100)
        sub = rospy.Subscriber("/joy", Joy, lambda m: received.append(m), queue_size=10)
        odom_pub = rospy.Publisher("/state_estimation", Odometry, latch=True, queue_size=1)
        await self.until(lambda: sub.get_num_connections() and odom_pub.get_num_connections())
        odom = Odometry()
        odom.header.frame_id = "map"
        odom.pose.pose.orientation.w = 1
        odom.pose.pose.position.x = 2.5
        odom.twist.twist.linear.x = 0.4
        odom_pub.publish(odom)

        async def send(socket, op, **args):
            await socket.send(json.dumps(dict(op=op, **args)))
            return json.loads(await asyncio.wait_for(socket.recv(), 2))

        async def axes(forward, turn):
            await self.until(lambda: received and list(received[-1].axes[3:5]) == [turn, forward])
            self.assertGreater(received[-1].axes[5], -0.1)
            self.assertGreaterEqual(len(received[-1].buttons), 6)

        uri = "ws://127.0.0.1:18765"
        async with websockets.connect(uri) as first, websockets.connect(uri) as second:
            self.assertFalse((await send(first, "drive", forward=1, turn=0))["ok"])
            reply = await send(first, "acquire")
            self.assertTrue(reply["owner"])
            self.assertFalse((await send(second, "acquire"))["ok"])
            self.assertFalse((await send(second, "drive", forward=1, turn=0))["ok"])
            for forward, turn in [(0.5, 0), (-0.5, 0), (0, 0.25), (0, -0.25)]:
                self.assertTrue((await send(first, "drive", forward=forward, turn=turn))["ok"])
                await axes(forward, turn)
            reply = await send(second, "status")
            self.assertEqual(reply["odom"]["x"], 2.5)
            self.assertAlmostEqual(reply["odom"]["linear_mps"], 0.4)
            self.assertFalse((await send(first, "drive", forward=3, turn=0))["ok"])
            await send(first, "stop")
            await axes(0, 0)
            await send(first, "drive", forward=0.5, turn=0)
            await axes(0.5, 0)
            await axes(0, 0)  # no more input: wall-clock watchdog
            self.assertFalse((await send(first, "status"))["owner"])
            self.assertTrue((await send(second, "acquire"))["ok"])
            await send(second, "drive", forward=-0.5, turn=0)
            await axes(-0.5, 0)
            second.transport.abort()  # drop TCP without a WebSocket close frame
            await axes(0, 0)
            self.assertTrue((await send(first, "acquire"))["ok"])
            self.assertFalse((await send(first, "release"))["owner"])


if __name__ == "__main__":
    rospy.init_node("test_websocket_teleop")
    rostest.rosrun("websocket_control", "websocket_teleop", TeleopTest)
