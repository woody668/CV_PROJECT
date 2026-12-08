#!/usr/bin/env python3
"""ROS adapter for two Garage ground robots, one map and one allocator."""
import json
import time

import cv2
import message_filters
import numpy as np
import rospy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from rospy.numpy_msg import numpy_msg
from sensor_msgs import point_cloud2
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import Header, String

from garage_team.coordination import Planner
from garage_team.grid import Grid


NAMES = ('robot_1', 'robot_2')
XYZI = [PointField(name, 4*i, PointField.FLOAT32, 1)
        for i, name in enumerate(('x', 'y', 'z', 'intensity'))]


class Vehicle:
    def __init__(self, name):
        self.name = name
        ns = '/' + name + '/'
        self.command = rospy.Publisher(ns+'team/command', Path, queue_size=1)
        self.route = rospy.Publisher(ns+'team/route', Path, queue_size=1, latch=True)
        self.obstacles = rospy.Publisher(ns+'added_obstacles', PointCloud2, queue_size=1)
        self.mode = ('startup', 0.)
        self.sample = None
        self.consumed = rospy.Time()
        self.mode_sub = rospy.Subscriber(ns+'team/mode', String, self.on_mode, queue_size=1)
        scan = message_filters.Subscriber(ns+'registered_scan', PointCloud2, queue_size=2)
        pose = message_filters.Subscriber(ns+'state_estimation_at_scan', Odometry, queue_size=2)
        self.sync = message_filters.TimeSynchronizer([scan, pose], 10)
        self.sync.registerCallback(self.observe)

    def on_mode(self, msg):
        self.mode = (msg.data, time.monotonic())

    def observe(self, scan, odom):
        if scan.header.frame_id == odom.header.frame_id == 'map':
            p = odom.pose.pose.position
            self.sample = (scan, (p.x, p.y, p.z), time.monotonic())


class Team:
    def __init__(self):
        cv2.setNumThreads(1)
        self.grid = Grid(rospy.get_param('~resolution'), rospy.get_param('~side_cells'),
                         rospy.get_param('~sensor_range'))
        policy = rospy.get_param('~policy')
        if policy not in ('nearest', 'cooperative'):
            raise ValueError('policy: nearest / cooperative')
        self.planner = Planner(self.grid, policy, rospy.get_param('~weights'))
        self.lookahead = rospy.get_param('~lookahead')
        self.timeout = rospy.get_param('~heartbeat_timeout')
        self.vehicles = {name:Vehicle(name) for name in NAMES}
        self.map_pub = rospy.Publisher('/team/map', numpy_msg(OccupancyGrid), queue_size=1, latch=True)
        self.status = rospy.Publisher('/team/status', String, queue_size=1, latch=True)

    def publish_map(self, header):
        msg = numpy_msg(OccupancyGrid)()
        msg.header = header
        msg.info.width = msg.info.height = self.grid.side
        msg.info.resolution = self.grid.res
        msg.info.origin.orientation.w = 1
        msg.info.origin.position.x = msg.info.origin.position.y = -(self.grid.side//2)*self.grid.res
        msg.data = self.grid.occupancy().ravel()
        self.map_pub.publish(msg)

    def tick(self):
        now, wall = rospy.Time.now(), time.monotonic()
        header = Header(stamp=now, frame_id='map')
        samples = {r:v.sample for r,v in self.vehicles.items() if v.sample is not None}
        poses = {r:s[1] for r,s in samples.items()}
        active, states = [], {}
        for r, veh in self.vehicles.items():
            mode, seen = veh.mode
            states[r] = 'offline'
            if r not in samples:
                continue
            scan, pose, received = samples[r]
            peer = NAMES[1] if r == NAMES[0] else NAMES[0]
            if scan.header.stamp > veh.consumed:
                xyz = np.array(list(point_cloud2.read_points(scan, ('x','y','z'), skip_nans=True)),
                               dtype=float).reshape(-1,3)
                self.grid.update(pose, xyz, poses.get(peer))
                veh.consumed = scan.header.stamp
            age = max(wall-received, wall-seen, (now-scan.header.stamp).to_sec())
            if age <= self.timeout:
                states[r] = mode
                if mode == 'auto':
                    active.append(r)
            if peer in poses:
                x,y,z = poses[peer]
                footprint = [(x+dx*.12,y+dy*.12,z,200.) for dx in range(-3,4) for dy in range(-3,4)]
                veh.obstacles.publish(point_cloud2.create_cloud(header, XYZI, footprint))
        cells = {r:self.grid.cell(*p[:2]) for r,p in poses.items()}
        cells = {r:p for r,p in cells.items() if self.grid.inside(p)}
        active = [r for r in active if r in cells]
        chosen, paths, waits, reasons = self.planner.plan(cells, active, now.to_sec())
        record = dict(stamp=now.to_sec(), policy=self.planner.policy, map_version=self.grid.version,
                      revision=self.planner.revision, known_cells=int(np.count_nonzero(self.grid.votes)),
                      frontiers=len(self.planner.book.tasks), events=self.planner.events, robots={})
        for r, veh in self.vehicles.items():
            path = Path(header=header)
            for cell in paths.get(r, []):
                p = PoseStamped(header=header)
                p.pose.position.x, p.pose.position.y = self.grid.xy(cell)
                p.pose.orientation.w = 1
                path.poses.append(p)
            veh.route.publish(path)
            step = Path(header=header)
            if path.poses and r not in waits:
                index = min(len(path.poses)-1, max(1, int(self.lookahead/self.grid.res)))
                step.poses = [path.poses[index]]
            veh.command.publish(step)
            target = self.planner.book.tasks.get(chosen.get(r))
            record['robots'][r] = dict(mode=states[r], task=chosen.get(r), reason=reasons.get(r,'offline'),
                                       pose=poses.get(r), goal=self.grid.xy(target.cell) if target else None,
                                       route_m=max(0,len(path.poses)-1)*self.grid.res,
                                       visible_cells=len(target.visible) if target else 0)
        self.publish_map(header)
        self.status.publish(json.dumps(record))


if __name__ == '__main__':
    rospy.init_node('team_exploration')
    coordinator = Team()
    rate = rospy.Rate(1/rospy.get_param('~period'))
    while not rospy.is_shutdown():
        coordinator.tick()
        rate.sleep()
