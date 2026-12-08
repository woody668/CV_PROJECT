#!/usr/bin/env python3
"""Collect live assignments and odometric progress; run against explore.launch."""
import argparse
import json
import math
import os
import signal
import time
import xmlrpc.client

import rosgraph
import rospy
from nav_msgs.msg import Odometry
from robot_control.srv import Control
from std_msgs.msg import String


class Monitor:
    def __init__(self):
        self.last = {}
        self.history = []
        self.travel = [0., 0.]
        self.pose = [None, None]
        for index in range(2):
            rospy.Subscriber('/robot_%d/state_estimation' % (index+1), Odometry,
                             self.odom, callback_args=index, queue_size=2)
        rospy.Subscriber('/team/status', String, self.observe, queue_size=20)

    def odom(self, msg, index):
        p = msg.pose.pose.position
        xy = (p.x, p.y)
        if self.pose[index]:
            self.travel[index] += math.dist(xy, self.pose[index])
        self.pose[index] = xy

    def observe(self, msg):
        row = json.loads(msg.data)
        row['travel_m'] = self.travel.copy()
        ids = [item['task'] for item in row['robots'].values() if item['task'] is not None]
        row['unique'] = len(ids) == len(set(ids))
        self.history.append(row)
        self.last = row

    def until(self, predicate, timeout=90):
        deadline = time.monotonic()+timeout
        while not rospy.is_shutdown() and time.monotonic() < deadline:
            if self.last and predicate(self.last):
                return self.last
            time.sleep(.08)
        raise RuntimeError('等待条件超时 ' + str(self.last))


def verify(args):
    mon = Monitor()
    snapshots = {}
    def dual(row):
        return all(v['task'] is not None for v in row['robots'].values())
    first = mon.until(dual)
    assert first['policy'] == args.policy
    snapshots['start'] = first
    start_travel = first['travel_m']
    snapshots['exploring'] = mon.until(lambda r: dual(r) and r['known_cells'] > first['known_cells']
                                        and all(a-b > 1 for a,b in zip(r['travel_m'],start_travel)))
    if args.policy == 'cooperative':
        cmd = rospy.ServiceProxy('/robot_1/robot_control/command', Control)
        def op(action):
            result = cmd('team_verify', action, 0, 0, 0, 0)
            assert result.ok, result
        op('acquire')
        try:
            limit = time.monotonic()+10
            while time.monotonic()<limit:
                op('stop')
                row = mon.last
                if row['robots']['robot_1']['mode']=='manual' and row['robots']['robot_1']['task'] is None:
                    snapshots['manual'] = row
                    break
                time.sleep(.08)
            assert 'manual' in snapshots
        finally:
            op('release')
        snapshots['standby'] = mon.until(lambda r:r['robots']['robot_1']['mode']=='standby'
                                          and r['robots']['robot_2']['task'] is not None)
        op('resume')
        snapshots['resumed'] = mon.until(dual)
        # Freeze only the local scan-at-time producer, keeping the base watchdog alive.
        master = rosgraph.Master('/team_check')
        uri = master.lookupNode('/robot_1/sensorScanGeneration')
        proxy = xmlrpc.client.ServerProxy(uri)
        code, _, pid = proxy.getPid('/team_check')
        assert code == 1
        os.kill(pid, signal.SIGSTOP)
        try:
            snapshots['offline'] = mon.until(lambda r:r['robots']['robot_1']['mode']=='offline'
                                             and r['robots']['robot_1']['task'] is None
                                             and r['robots']['robot_2']['task'] is not None)
            then = snapshots['offline']['travel_m'][1]
            snapshots['peer_continues'] = mon.until(lambda r:r['travel_m'][1] > then+.4)
        finally:
            os.kill(pid, signal.SIGCONT)
        snapshots['recovered'] = mon.until(dual)
        for key in ('manual', 'offline'):
            row = snapshots[key]
            peer = row['robots']['robot_2']
            # The same task ID must be released and acquired in the decision log.
            relevant = [d for d in mon.history if d['stamp'] <= row['stamp']
                        and row['stamp'] - d['stamp'] < 2.5]
            assert any(
                d['robots']['robot_2']['reason'] == 'handoff'
                and any(e == dict(robot='robot_1', task=peer['task'], change='release')
                        for e in d['events'])
                and d['robots']['robot_2']['task'] == peer['task']
                for d in relevant
            ), row
    assert all(r['unique'] for r in mon.history)
    data = dict(policy=args.policy, samples=len(mon.history), unique_all=True,
                snapshots=snapshots, decisions=mon.history)
    with open(args.output, 'x') as file:
        json.dump(data, file, ensure_ascii=False, separators=(',', ':'))
    for stage, row in snapshots.items():
        print(stage, row['stamp'],row['known_cells'],row['travel_m'],
              {r:v['task'] for r,v in row['robots'].items()})


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('policy', choices=['nearest','cooperative'])
    parser.add_argument('output')
    rospy.init_node('verify_team')
    verify(parser.parse_args())
