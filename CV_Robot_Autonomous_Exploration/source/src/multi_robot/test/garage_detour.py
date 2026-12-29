#!/usr/bin/env python3
"""Run on a fresh M1 Garage. The two test fixtures last for this world."""
import argparse
import asyncio
import json
import websockets
import math
import time

import rospy
from gazebo_msgs.srv import SpawnModel
from geometry_msgs.msg import Pose, TwistStamped
from nav_msgs.msg import Odometry, Path
from std_msgs.msg import String


def topic(name, leaf):
    return ("/" + name if name else "") + "/" + leaf


async def remote(robot, action, **fields):
    port = {"": 8765, "robot_1": 8771, "robot_2": 8772}[robot]
    async with websockets.connect("ws://127.0.0.1:%d/" % port) as ws:
        await ws.send(json.dumps(dict(op=action, **fields)))
        reply = json.loads(await asyncio.wait_for(ws.recv(), 6))
        assert reply["ok"], reply


def trial(robot, peer, y):
    def pose(name):
        msg = rospy.wait_for_message(topic(name, 'state_estimation'), Odometry, 5)
        p = msg.pose.pose.position
        return p.x, p.y

    box_x, half = 2.2, 0.23
    box = Pose()
    box.position.x, box.position.y, box.position.z = box_x, y, 0.65
    box.orientation.w = 1
    geom = '<geometry><box><size>0.46 0.46 1.3</size></box></geometry>'
    sdf = ("<sdf version='1.6'><model name='box'><static>true</static><link name='link'>"
           + "<collision name='wall'>" + geom + "</collision><visual name='wall'>" + geom
           + "</visual></link></model></sdf>")
    result = rospy.ServiceProxy('/gazebo/spawn_sdf_model', SpawnModel)(
        'detour_' + robot, sdf, '', box, 'world')
    assert result.success, result.status_message
    rospy.sleep(2)
    applied, feedback = [], []
    subs = [
        rospy.Subscriber(topic(robot, "chassis/applied"), TwistStamped,
                         lambda m: applied.append(abs(m.twist.linear.x)), queue_size=5),
        rospy.Subscriber(topic(robot, "chassis/pose_speed"), String,
                         lambda m: feedback.append(abs(json.loads(m.data)["twist"]["linear"])), queue_size=5)
    ]
    start = pose(robot)
    assert math.hypot(start[0], start[1]-y) < 0.1, start
    still = pose(peer) if peer else None
    asyncio.run(remote(robot, 'navigate', x=4.4, y=y))
    path = rospy.wait_for_message(topic(robot, 'path'), Path, 10)
    counts = [len(path.poses)]
    path_sub = rospy.Subscriber(topic(robot, 'path'), Path,
                                lambda msg: counts.append(len(msg.poses)), queue_size=1)
    begin = rospy.Time.now().to_sec()
    wall_limit = time.monotonic() + 80
    clearance, lateral, drift = float('inf'), 0, 0
    trajectory = []
    try:
        while time.monotonic() < wall_limit:
            x, py = pose(robot)
            if peer:
                px, p_y = pose(peer)
                drift = max(drift, math.hypot(px-still[0], p_y-still[1]))
            # A 0.6 x 0.6 m chassis fits in a circle of radius sqrt(0.18).
            margin = math.hypot(max(0, abs(x-box_x)-half), max(0, abs(py-y)-half)) - math.sqrt(.18)
            clearance = min(clearance, margin)
            lateral = max(lateral, abs(py-y))
            trajectory.append([round(x, 3), round(py, 3)])
            if margin < 0 or math.hypot(x-4.4, py-y) < .35:
                break
            rospy.sleep(.1)
    finally:
        asyncio.run(remote(robot, 'standby'))
        for sub in subs:
            sub.unregister()
        path_sub.unregister()
    row = dict(robot=robot or "single", max_applied_mps=max(applied, default=0),
               max_woosh_feedback_mps=max(feedback, default=0), goal_error=math.hypot(x-4.4, py-y), min_clearance=clearance,
               max_lateral=lateral, peer_drift=drift if peer else None, max_path_points=max(counts),
               sim_seconds=rospy.Time.now().to_sec()-begin, trajectory=trajectory)
    print(json.dumps({k:v for k,v in row.items() if k!='trajectory'}), flush=True)
    assert row['max_applied_mps'] > .05 and row['max_woosh_feedback_mps'] > .05, row
    assert clearance > 0 and drift < .03 and row['goal_error'] < .35 and max(counts)>1, row
    rospy.sleep(1)
    return row


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument("output")
    parser.add_argument("--single", action="store_true")
    args = parser.parse_args()
    rospy.init_node("detour_check")
    rows = [trial("", None, 0.)] if args.single else [
        trial("robot_1", "robot_2", -1.5), trial("robot_2", "robot_1", 1.5)]
    with open(args.output, "x") as out:
        json.dump(rows, out, indent=2)
