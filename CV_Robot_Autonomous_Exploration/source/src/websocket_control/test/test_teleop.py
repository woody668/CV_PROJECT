#!/usr/bin/env python3
import asyncio
import json
import time
import unittest
from collections import deque

import rospy
import rostest
import websockets
from geometry_msgs.msg import PointStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Joy


async def send(ws, op, **fields):
    await ws.send(json.dumps(dict(op=op, **fields)))
    return json.loads(await asyncio.wait_for(ws.recv(), 7))


async def until(predicate):
    deadline = time.monotonic() + 4
    while not predicate():
        if time.monotonic() > deadline:
            raise AssertionError("Timed out waiting for a ROS message")
        await asyncio.sleep(0.02)


class TeleopTest(unittest.TestCase):
    def test_transitions(self):
        asyncio.run(self.exercise())

    async def exercise(self):
        joys, selected = deque(maxlen=20), deque(maxlen=20)
        jsub = rospy.Subscriber("joy", Joy, joys.append)
        gsub = rospy.Subscriber("selected_waypoint", PointStamped, selected.append)
        odom = rospy.Publisher("state_estimation", Odometry, queue_size=1)
        goal = rospy.Publisher("tare_waypoint", PointStamped, queue_size=1)
        await until(lambda: goal.get_num_connections() and odom.get_num_connections() >= 2 and joys)

        def waypoint(x):
            msg = PointStamped()
            msg.header.stamp = rospy.Time.now()
            msg.header.frame_id = "map"
            msg.point.x = x
            goal.publish(msg)

        speed = 0.4

        async def stream():
            while True:
                msg = Odometry()
                msg.header.stamp = rospy.Time.now()
                msg.pose.pose.position.x = 2.5
                msg.pose.pose.orientation.w = 1
                msg.twist.twist.linear.x = speed
                odom.publish(msg)
                await asyncio.sleep(0.025)

        feed = asyncio.create_task(stream())
        uri = "ws://127.0.0.1:18765"
        try:
            async with websockets.connect(uri) as driver, websockets.connect(uri) as other:
                waypoint(1)
                await asyncio.sleep(.1)
                self.assertFalse(selected)
                resume = asyncio.create_task(send(driver, "resume"))
                await asyncio.sleep(.1)
                waypoint(2)
                self.assertEqual((await resume)["mode"], "auto")
                await until(lambda: selected and selected[-1].point.x == 2)
                acquire = asyncio.create_task(send(driver, "acquire"))
                await asyncio.sleep(.25)
                self.assertFalse(acquire.done())
                self.assertEqual((await send(other, "status"))["mode"], "standby")
                self.assertFalse((await send(other, "drive", forward=1, turn=0))["ok"])
                speed = 0.0
                reply = await acquire
                self.assertTrue(reply["owner"])
                self.assertEqual(reply["mode"], "manual")
                self.assertFalse((await send(other, "acquire"))["ok"])
                self.assertFalse((await send(other, "resume"))["ok"])
                waypoint(3)
                for f, t in [(.5, 0), (-.5, 0), (0, .25), (0, -.25)]:
                    self.assertTrue((await send(driver, "drive", forward=f, turn=t))["ok"])
                    await until(lambda: list(joys[-1].axes[3:5]) == [t, f])
                self.assertEqual((await send(other, "status"))["odom"]["x"], 2.5)
                self.assertFalse((await send(driver, "drive", forward=3, turn=0))["ok"])
                self.assertTrue((await send(driver, "stop"))["ok"])
                await until(lambda: joys[-1].axes[3:5] == (0, 0))
                self.assertTrue((await send(driver, "drive", forward=.5, turn=0))["ok"])
                await asyncio.sleep(.7)
                self.assertEqual((await send(driver, "status"))["mode"], "standby")
                self.assertEqual(selected[-1].point.x, 2)
                self.assertTrue((await send(driver, "acquire"))["ok"])
                driver.transport.abort()
                await asyncio.sleep(.15)
                self.assertEqual((await send(other, "status"))["mode"], "standby")
                resume = asyncio.create_task(send(other, "resume"))
                await asyncio.sleep(.15)
                self.assertFalse(resume.done())
                waypoint(4)
                self.assertEqual((await resume)["mode"], "auto")
                await until(lambda: selected[-1].point.x == 4)
                self.assertEqual((await send(other, "standby"))["mode"], "standby")
        finally:
            feed.cancel()
            jsub.unregister()
            gsub.unregister()


if __name__ == "__main__":
    rospy.init_node("test_websocket_teleop")
    rostest.rosrun("websocket_control", "websocket_teleop", TeleopTest)
