#!/usr/bin/env python3
"""Garage: check a box entering, blocking and leaving the route."""
import argparse
import asyncio
import json
import math
import time

import rospy
import websockets
from gazebo_msgs.msg import ModelState, ModelStates
from gazebo_msgs.srv import DeleteModel, SetModelState, SpawnModel
from geometry_msgs.msg import Pose, TwistStamped
from nav_msgs.msg import Odometry, Path
from sensor_msgs import point_cloud2
from sensor_msgs.msg import PointCloud2


class Trial:
    def __init__(self):
        self.odom = None
        self.models = {}
        self.paths = []
        self.scan_times = []
        self.lidar_hit_times = []
        self.trajectory = []
        self.states = []
        self.obstacle_name = "dynamic_obstacle"
        rospy.Subscriber("/state_estimation", Odometry, self.on_odom, queue_size=5)
        rospy.Subscriber("/gazebo/model_states", ModelStates, self.on_models, queue_size=5)
        rospy.Subscriber("/path", Path, self.on_path, queue_size=5)
        rospy.Subscriber("/registered_scan", PointCloud2, self.on_scan, queue_size=1)
        rospy.Subscriber("/chassis/applied", TwistStamped,
                         self.on_applied, queue_size=10)
        self.applied = []

    def on_odom(self, message):
        self.odom = message

    def on_models(self, message):
        self.models = dict(zip(message.name, message.pose))

    def on_path(self, message):
        points = tuple((round(p.pose.position.x, 1), round(p.pose.position.y, 1))
                       for p in message.poses)
        self.paths.append({"wall_time": time.monotonic(), "stamp": message.header.stamp.to_sec(),
                           "points": len(message.poses), "fingerprint": points})

    def on_applied(self, message):
        self.applied.append({"wall_time": time.monotonic(),
                             "linear_mps": message.twist.linear.x,
                             "angular_rps": message.twist.angular.z})

    def on_scan(self, message):
        self.scan_times.append(time.monotonic())
        if self.obstacle_name not in self.models:
            return
        p = self.models[self.obstacle_name].position
        found = False
        for x, y, z in point_cloud2.read_points(message, field_names=("x", "y", "z"), skip_nans=True):
            if abs(x-p.x) <= 0.42 and abs(y-p.y) <= 0.42 and 0.1 <= z <= 1.4:
                found = True
                break
        if found:
            self.lidar_hit_times.append(time.monotonic())

    def pose(self):
        if self.odom is None:
            return None
        p = self.odom.pose.pose.position
        return float(p.x), float(p.y)

    def speed(self):
        if self.odom is None:
            return 0.0
        twist = self.odom.twist.twist
        return math.hypot(twist.linear.x, twist.linear.y)

    def obstacle_pose(self):
        pose = self.models.get(self.obstacle_name)
        if pose is None:
            return None
        return pose.position.x, pose.position.y

    def sample(self, stage):
        pose = self.pose()
        obstacle = self.obstacle_pose()
        if pose is None:
            return
        x, y = pose
        if obstacle is None:
            clearance = None
        else:
            ox, oy = obstacle
            clearance = math.hypot(max(0.0, abs(x-ox)-0.275),
                                   max(0.0, abs(y-oy)-0.275)) - math.sqrt(0.18)
        self.trajectory.append({"wall_time": time.monotonic(), "stage": stage,
                                "x": x, "y": y, "speed_mps": self.speed(),
                                "obstacle": obstacle, "clearance_m": clearance})


async def command(action, **fields):
    async with websockets.connect("ws://127.0.0.1:8765/", close_timeout=0.25) as socket:
        await socket.send(json.dumps({"op": action, **fields}))
        reply = json.loads(await asyncio.wait_for(socket.recv(), 8))
        if not reply.get("ok"):
            raise RuntimeError(action + " failed: " + json.dumps(reply, ensure_ascii=False))
        return reply


def wait_for(trial, predicate, label, timeout):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline and not rospy.is_shutdown():
        if predicate():
            return
        rospy.sleep(0.05)
    raise RuntimeError("timeout: " + label)


def set_obstacle(y):
    state = ModelState()
    state.model_name = "dynamic_obstacle"
    state.reference_frame = "world"
    state.pose.position.x = 1.8
    state.pose.position.y = y
    state.pose.position.z = 0.65
    state.pose.orientation.w = 1.0
    response = rospy.ServiceProxy("/gazebo/set_model_state", SetModelState)(state)
    if not response.success:
        raise RuntimeError("Failed to reposition obstacle: " + response.status_message)


def main(output):
    rospy.init_node("dynamic_obstacle_check")
    rospy.wait_for_service("/gazebo/spawn_sdf_model", timeout=30)
    rospy.wait_for_service("/gazebo/set_model_state", timeout=30)
    trial = Trial()
    output_record = {"scenario": "garage_dynamic_obstacle", "status": "running"}
    model_spawned = False
    try:
        wait_for(trial, lambda: trial.pose() is not None, "Gazebo odometry", 20)
        start = trial.pose()
        if math.hypot(start[0], start[1]) > 0.2:
            raise RuntimeError("Single robot must start near the Garage origin: " + str(start))
        obstacle = Pose()
        obstacle.position.x = 1.8
        obstacle.position.y = 0.9
        obstacle.position.z = 0.65
        obstacle.orientation.w = 1.0
        geometry = "<geometry><box><size>0.55 0.55 1.3</size></box></geometry>"
        sdf = ("<sdf version='1.6'><model name='dynamic_obstacle'><static>false</static>"
               "<link name='link'><gravity>false</gravity><inertial><mass>20</mass>"
               "<inertia><ixx>1</ixx><iyy>1</iyy><izz>1</izz><ixy>0</ixy><ixz>0</ixz><iyz>0</iyz></inertia>"
               "</inertial><collision name='collision'>" + geometry + "</collision>"
               "<visual name='visual'>" + geometry + "</visual></link></model></sdf>")
        spawn = rospy.ServiceProxy("/gazebo/spawn_sdf_model", SpawnModel)
        response = spawn("dynamic_obstacle", sdf, "", obstacle, "world")
        if not response.success:
            raise RuntimeError("Failed to spawn obstacle: " + response.status_message)
        model_spawned = True
        wait_for(trial, lambda: trial.obstacle_pose() is not None and trial.lidar_hit_times,
                 "LiDAR detected the box beside the route", 12)
        side_seen = len(trial.lidar_hit_times)
        asyncio.run(command("navigate", x=4.4, y=0.0))
        wait_for(trial, lambda: trial.pose()[0] > 0.25 and trial.speed() > 0.1,
                 "navigation motion started", 20)
        pre_entry_speed = trial.speed()
        entry_time = time.monotonic()
        set_obstacle(0.0)
        entry_pose = trial.pose()
        min_speed = trial.speed()
        max_lateral = abs(entry_pose[1])
        blocked_deadline = time.monotonic() + 3.0
        while time.monotonic() < blocked_deadline and not rospy.is_shutdown():
            trial.sample("obstacle_blocking_path")
            current = trial.pose()
            max_lateral = max(max_lateral, abs(current[1]))
            min_speed = min(min_speed, trial.speed())
            rospy.sleep(0.05)
        blocking_lidar_hits = sum(timestamp >= entry_time for timestamp in trial.lidar_hit_times)
        clear_time = time.monotonic()
        set_obstacle(0.9)
        clear_position = trial.pose()
        clear_speed = trial.speed()
        arrival_deadline = time.monotonic() + 45.0
        while time.monotonic() < arrival_deadline and not rospy.is_shutdown():
            trial.sample("obstacle_cleared")
            if math.hypot(trial.pose()[0]-4.4, trial.pose()[1]) < 0.35:
                break
            rospy.sleep(0.05)
        final_pose = trial.pose()
        goal_error = math.hypot(final_pose[0]-4.4, final_pose[1])
        min_clearance = min(row["clearance_m"] for row in trial.trajectory
                            if row["clearance_m"] is not None)
        path_fingerprints = list(dict.fromkeys(
            item["fingerprint"] for item in trial.paths if item["fingerprint"]))
        output_record = {
            "scenario": "garage_dynamic_obstacle",
            "status": "passed",
            "obstacle": {"model": "dynamic_obstacle", "box_m": [0.55, 0.55, 1.3],
                         "center_x_m": 1.8, "initial_y_m": 0.9,
                         "blocking_y_m": 0.0, "clear_y_m": 0.9,
                         "blocked_duration_wall_s": round(clear_time-entry_time, 3)},
            "start_pose_m": start,
            "pre_entry_speed_mps": pre_entry_speed,
            "min_speed_during_block_mps": min_speed,
            "speed_reduction_ratio": min_speed/pre_entry_speed,
            "obstacle_lidar_hits_before_entry": side_seen,
            "obstacle_lidar_hits_during_block": blocking_lidar_hits,
            "min_clearance_m": min_clearance,
            "max_lateral_offset_during_block_m": max_lateral,
            "pose_when_obstacle_cleared_m": clear_position,
            "speed_when_obstacle_cleared_mps": clear_speed,
            "final_pose_m": final_pose,
            "goal_error_m": goal_error,
            "path_message_count": len(trial.paths),
            "distinct_path_fingerprints": len(path_fingerprints),
            "lidar_scan_count": len(trial.scan_times),
            "trajectory": trial.trajectory,
            "applied_velocity_samples": trial.applied,
            "path_summaries": [{"wall_time": item["wall_time"], "stamp": item["stamp"],
                                 "points": item["points"]} for item in trial.paths],
        }
        slowed = min_speed <= pre_entry_speed * 0.8
        diverted = max_lateral >= 0.45
        checks = {
            "lidar_observed": blocking_lidar_hits > 0,
            "positive_clearance": min_clearance > 0.02,
            "slowed_or_diverted": slowed or diverted,
            "goal_reached": goal_error < 0.35,
            "path_changed": len(path_fingerprints) >= 2,
        }
        output_record["checks"] = checks
        output_record["status"] = "passed" if all(checks.values()) else "failed"
        with open(output, "x", encoding="utf-8") as stream:
            json.dump(output_record, stream, ensure_ascii=False, indent=2)
            stream.write("\n")
        print(json.dumps({key: value for key, value in output_record.items()
                          if key not in ("trajectory", "applied_velocity_samples", "path_summaries")},
                         ensure_ascii=False), flush=True)
        if not all(checks.values()):
            raise AssertionError("Dynamic obstacle acceptance failed: " + json.dumps(checks))
    finally:
        try:
            asyncio.run(command("standby"))
        except Exception:
            pass
        if model_spawned:
            try:
                rospy.ServiceProxy("/gazebo/delete_model", DeleteModel)("dynamic_obstacle")
            except Exception:
                pass


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("output")
    args = parser.parse_args()
    main(args.output)