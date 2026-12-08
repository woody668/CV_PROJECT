#!/usr/bin/env python3
"""Run on a fresh M1 Garage. The two test fixtures last for this world."""
import json
import math
import time

import rospy
from gazebo_msgs.srv import SpawnModel
from geometry_msgs.msg import Pose
from nav_msgs.msg import Odometry, Path
from robot_control.srv import Control


def trial(robot, peer, y):
    def pose(name):
        msg = rospy.wait_for_message('/' + name + '/state_estimation', Odometry, 5)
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
    cmd = rospy.ServiceProxy('/' + robot + '/robot_control/command', Control)
    start = pose(robot)
    assert math.hypot(start[0], start[1]-y) < 0.1, start
    still = pose(peer)
    assert cmd('detour', 'navigate', 0, 0, 4.4, y).ok
    path = rospy.wait_for_message('/' + robot + '/path', Path, 10)
    counts = [len(path.poses)]
    path_sub = rospy.Subscriber('/' + robot + '/path', Path,
                                lambda msg: counts.append(len(msg.poses)), queue_size=1)
    begin = rospy.Time.now().to_sec()
    wall_limit = time.monotonic() + 80
    clearance, lateral, drift = float('inf'), 0, 0
    trajectory = []
    try:
        while time.monotonic() < wall_limit:
            x, py = pose(robot)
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
        cmd('detour', 'standby', 0, 0, 0, 0)
        path_sub.unregister()
    row = dict(robot=robot, goal_error=math.hypot(x-4.4, py-y), min_clearance=clearance,
               max_lateral=lateral, peer_drift=drift, max_path_points=max(counts),
               sim_seconds=rospy.Time.now().to_sec()-begin, trajectory=trajectory)
    print(json.dumps({k:v for k,v in row.items() if k!='trajectory'}), flush=True)
    assert clearance > 0 and drift < .03 and row['goal_error'] < .35 and max(counts)>1, row
    rospy.sleep(1)
    return row


if __name__ == '__main__':
    import sys
    rospy.init_node('detour_check')
    rows = [trial('robot_1','robot_2',-1.5), trial('robot_2','robot_1',1.5)]
    with open(sys.argv[1], 'x') as out:
        json.dump(rows, out, indent=2)
