#!/usr/bin/env python3
import asyncio
import math
import time

import rospy
import websockets
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry

from woosh_chassis.protocol import ProtocolError
from woosh_chassis.simulator import Simulator


class GazeboPlant:
    def __init__(self):
        self.robot_id = rospy.get_param("~robot_id")
        self.applied = rospy.Publisher("chassis/applied", TwistStamped, queue_size=1)
        self.sample = None
        self.distance = 0.0
        rospy.Subscriber("state_estimation", Odometry, self.odometry, queue_size=1)

    def odometry(self, msg):
        pose, twist = msg.pose.pose, msg.twist.twist
        x, y, q = pose.position.x, pose.position.y, pose.orientation
        stamp = msg.header.stamp.to_sec()
        if self.sample:
            old_stamp, _, old = self.sample
            if stamp <= old_stamp:
                return
            self.distance += math.hypot(x-old["pose"]["x"], y-old["pose"]["y"])
        yaw = math.atan2(2*(q.w*q.z + q.x*q.y), 1-2*(q.y*q.y + q.z*q.z))
        self.sample = (stamp, time.monotonic(), dict(
            robotId=self.robot_id, mapId=1, mileage=int(self.distance),
            pose=dict(x=x, y=y, theta=yaw),
            twist=dict(linear=twist.linear.x, angular=twist.angular.z)))

    def feedback(self):
        sample = self.sample
        if sample and time.monotonic() - sample[1] < 0.5:
            return sample[2]

    def publish(self, linear, angular):
        msg = TwistStamped()
        msg.header.stamp = rospy.Time.now()
        msg.twist.linear.x = linear
        msg.twist.angular.z = angular
        self.applied.publish(msg)

    def stop(self):
        if not rospy.is_shutdown():
            self.publish(0.0, 0.0)

    async def execute(self, linear, angular):
        if not self.applied.get_num_connections() or self.feedback() is None:
            raise ProtocolError("Actuator or odometry unavailable")
        sent_at = time.monotonic()
        self.publish(linear, angular)
        while time.monotonic() - sent_at < 0.3:
            _, received, state = self.sample
            measured = state["twist"]
            if (received > sent_at and abs(measured["linear"] - linear) < 1e-5
                    and abs(measured["angular"] - angular) < 1e-5):
                return
            await asyncio.sleep(0.007)
        raise ProtocolError("Odometry did not confirm execution")


async def main():
    plant = GazeboPlant()
    server = Simulator(plant, rospy.get_param("~linear_limit"), rospy.get_param("~angular_limit"))
    async with websockets.serve(server.handle, "127.0.0.1", rospy.get_param("~port"),
                                origins=[None], max_size=4096):
        timer = asyncio.create_task(server.watchdog())
        try:
            while not rospy.is_shutdown():
                await asyncio.sleep(0.05)
        finally:
            server.stop()
            timer.cancel()
            await asyncio.gather(timer, return_exceptions=True)


if __name__ == "__main__":
    rospy.init_node("chassis_sim")
    asyncio.run(main())
