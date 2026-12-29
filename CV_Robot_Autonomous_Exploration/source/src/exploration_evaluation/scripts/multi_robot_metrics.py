#!/usr/bin/env python3
"""Measure Garage joint coverage, travel and task state for one or two robots.

registered_scan is already registered by the ADEV bridge in the map frame. Use
consistent map voxel keys for the union. This passive collector never steers the robots.
"""

import csv
import numpy as np
import datetime
import json
import math
import os
import threading
import time

import rospy
from nav_msgs.msg import Odometry, OccupancyGrid
from sensor_msgs import point_cloud2
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import String


class Metrics:
    def __init__(self):
        self.lock = threading.RLock()
        self.resolution = float(rospy.get_param("~voxel_resolution", 0.30))
        self.z_min = float(rospy.get_param("~z_min", -2.0))
        self.z_max = float(rospy.get_param("~z_max", 3.0))
        self.sample_hz = float(rospy.get_param("~sample_rate_hz", 1.0))
        self.sim_budget = float(rospy.get_param("~sim_time_budget_sec", 60.0))
        if not (math.isfinite(self.resolution) and self.resolution > 0):
            raise ValueError("voxel_resolution must exceed 0")
        if not (math.isfinite(self.sample_hz) and self.sample_hz > 0):
            raise ValueError("sample_rate_hz must exceed 0")
        if not (math.isfinite(self.sim_budget) and self.sim_budget > 0):
            raise ValueError("sim_time_budget_sec must exceed 0")

        names = rospy.get_param("~robot_names", [])
        if isinstance(names, str):
            names = [item for item in names.split(",") if item]
        self.names = list(names) or ["robot_1"]
        namespaces = rospy.get_param("~namespaces", self.names)
        if isinstance(namespaces, str):
            namespaces = namespaces.split(",")
        if len(namespaces) != len(self.names):
            raise ValueError("namespaces count must match robot_names count")
        self.topics = {}
        self.voxels = {name: set() for name in self.names}
        self.poses = {}
        self.last_poses = {}
        self.distance = {name: 0.0 for name in self.names}
        self.last_cloud_stamp = {}
        self.status = {}
        self.combined = set()
        self.map = None
        self.cloud_file = None
        self.decisions = []
        self.status_events = 0
        self.finished = False
        self.wait_seconds = 0.0
        self.min_separation = None
        self.started_wall = datetime.datetime.now(datetime.timezone.utc)
        self.sim_start_time = rospy.Time.now().to_sec()
        self.last_status_time = self.sim_start_time
        self.sample_count = 0
        self.finish_reason = "running"
        self.run_id = rospy.get_param("~run_id", "run-" + self.started_wall.strftime("%Y%m%dT%H%M%SZ"))
        if not self.run_id or any(ch not in "abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789_.-" for ch in self.run_id):
            raise ValueError("run_id contains invalid characters")
        base = os.path.expanduser(rospy.get_param("~output_dir", "~/.ros/exploration_evaluation"))
        self.run_dir = os.path.join(base, self.run_id)
        os.makedirs(self.run_dir, exist_ok=False)
        if len(self.names) == 2:
            self.cloud_file = open(os.path.join(self.run_dir, "scans.f32"), "xb")
            self.index_file = open(os.path.join(self.run_dir, "frames.csv"), "x", newline="")
            self.index = csv.writer(self.index_file)
            self.index.writerow(["sec","robot","offset_points","count"])
            self.trajectory = open(os.path.join(self.run_dir, "trajectory.csv"), "x", newline="")
            self.tracks = csv.writer(self.trajectory)
            self.tracks.writerow(["sec","robot","x","y","z","qx","qy","qz","qw"])
            self.recording = not rospy.get_param("~release_from_standby", False)
            rospy.Subscriber("/team/map", OccupancyGrid, self.map_cb, queue_size=1)
        self.csv_file = open(os.path.join(self.run_dir, "timeseries.csv"), "w", newline="", encoding="utf-8")
        self.csv = csv.DictWriter(self.csv_file, fieldnames=[
            "elapsed_sim_time_sec", "wall_elapsed_sec", "union_voxels", "union_volume_m3",
            "overlap_voxels", "overlap_ratio", "distance_total_m", "distance_robot_1_m",
            "distance_robot_2_m", "new_volume_per_meter_m3", "min_separation_m",
            "waiting_seconds", "status_events", "known_cells", "frontiers", "reachable",
        ])
        self.csv.writeheader()
        self.metadata = {
            "run_id": self.run_id,
            "scenario": rospy.get_param("~scenario", "garage"),
            "method": rospy.get_param("~method", "unspecified"),
            "random_seed_label": rospy.get_param("~random_seed", ""),
            "robot_names": self.names,
            "voxel_resolution_m": self.resolution,
            "z_filter_m": [self.z_min, self.z_max],
            "sample_rate_hz": self.sample_hz,
            "sim_time_budget_sec": self.sim_budget,
            "adev_commit": rospy.get_param("~adev_commit", ""),
            "tare_commit": rospy.get_param("~tare_commit", ""),
            "started_at_utc": self.started_wall.isoformat(),
            "topics": {},
            "interpretation": {
                "union_volume_m3": "Union of all observed voxels in the map frame.",
                "overlap_ratio": "Shared voxel count divided by union count.",
                "new_volume_per_meter_m3": "Union volume gained per meter of team travel.",
                "min_separation_m": "Minimum planar separation from odometry. Use Gazebo contacts to detect collisions.",
            },
        }
        self.namespace_by_name = dict(zip(self.names, namespaces))
        for name in self.names:
            namespace = self.namespace_by_name[name].strip("/")
            prefix = ("/" + namespace) if namespace else ""
            scan_topic = prefix + "/registered_scan" if prefix else "/registered_scan"
            odom_topic = prefix + "/state_estimation_at_scan" if prefix else "/state_estimation_at_scan"
            self.topics[name] = {"scan": scan_topic, "odom": odom_topic}
            self.metadata["topics"][name] = self.topics[name]
            rospy.Subscriber(scan_topic, PointCloud2, self.cloud_cb, name, queue_size=1)
            rospy.Subscriber(odom_topic, Odometry, self.odom_cb, name, queue_size=5)
        self.team_topic = rospy.get_param("~team_status_topic", "/team/status")
        if rospy.get_param("~read_team_status", bool(len(self.names) > 1)):
            rospy.Subscriber(self.team_topic, String, self.status_cb, queue_size=5)
            self.metadata["topics"]["team_status"] = self.team_topic
        rospy.on_shutdown(self.finish)
        rospy.loginfo("M4 Recording directory: %s", self.run_dir)

    def release_from_standby(self):
        from robot_control.srv import Control
        deadline = time.monotonic() + 90
        while time.monotonic() < deadline:
            with self.lock:
                if all(self.voxels.values()) and len(self.poses) == len(self.names):
                    break
            time.sleep(0.1)
        else:
            raise RuntimeError("Missing initial scan or odometry")
        prefixes = ["/" + ns.strip("/") if ns else "" for ns in self.namespace_by_name.values()]
        for prefix in prefixes:
            rospy.wait_for_message(prefix + "/chassis/pose_speed", String, timeout=20)
        if prefixes == [""]:
            from geometry_msgs.msg import PointStamped
            rospy.wait_for_message("/tare_waypoint", PointStamped, timeout=45)
        with self.lock:
            self.metadata["start_poses"] = dict(self.poses)
            self.metadata["speed_settings"] = {
                prefix or "/": {
                    "max_speed_mps": rospy.get_param(prefix + "/pathFollower/maxSpeed"),
                    "chassis_limit_mps": rospy.get_param(prefix + "/chassis_client/linear_limit"),
                    "speed_fraction": rospy.get_param(prefix + "/manual_control/team_speed_fraction") if prefix else 1.0
                } for prefix in prefixes
            }
            self.sim_start_time = self.last_status_time = rospy.get_time()
            self.started_wall = datetime.datetime.now(datetime.timezone.utc)
            self.metadata["started_at_utc"] = self.started_wall.isoformat()
            self.distance = dict.fromkeys(self.names, 0.0)
            self.wait_seconds = 0.0
            self.status_events = 0
            self.metadata["sim_start_time"] = self.sim_start_time
            self.decisions.clear()
            self.combined.clear()
            self.recording = True
            self.min_separation = None
            for cells in self.voxels.values():
                cells.clear()
        for prefix in prefixes:
            command = rospy.ServiceProxy(prefix + "/robot_control/command", Control)
            result = command("m4", "resume", 0, 0, 0, 0)
            if not result.ok:
                raise RuntimeError("Could not start exploration " + prefix + " " + result.error)

    def map_cb(self, message):
        self.map = message

    def cloud_cb(self, message, name):
        stamp = message.header.stamp.to_sec()
        with self.lock:
            if self.finished or stamp and stamp <= self.last_cloud_stamp.get(name, -1):
                return
            self.last_cloud_stamp[name] = stamp
            target = self.voxels[name]
            points = list(point_cloud2.read_points(message, ("x","y","z"), skip_nans=True))
            if self.cloud_file and self.recording:
                self.index.writerow([stamp-self.sim_start_time, name, self.cloud_file.tell()//12, len(points)])
                self.cloud_file.write(np.asarray(points, dtype="<f4").tobytes())
            for x, y, z in points:
                if self.z_min <= z <= self.z_max:
                    key = (math.floor(x/self.resolution), math.floor(y/self.resolution), math.floor(z/self.resolution))
                    target.add(key)
                    self.combined.add(key)

    def odom_cb(self, message, name):
        p = message.pose.pose.position
        now = (float(p.x), float(p.y), float(p.z))
        with self.lock:
            if self.finished:
                return
            if self.cloud_file and self.recording:
                q = message.pose.pose.orientation
                self.tracks.writerow([message.header.stamp.to_sec()-self.sim_start_time, name,
                                      *now, q.x, q.y, q.z, q.w])
            previous = self.last_poses.get(name)
            if previous is not None:
                self.distance[name] += math.hypot(now[0] - previous[0], now[1] - previous[1])
            self.last_poses[name] = now
            self.poses[name] = now
            if len(self.names) > 1 and all(item in self.poses for item in self.names):
                a, b = (self.poses[item] for item in self.names[:2])
                separation = math.hypot(a[0] - b[0], a[1] - b[1])
                self.min_separation = separation if self.min_separation is None else min(self.min_separation, separation)

    def status_cb(self, message):
        try:
            value = json.loads(message.data)
        except (TypeError, ValueError):
            return
        with self.lock:
            self.accumulate_wait(rospy.get_time())
            self.status = value
            self.status_events += len(value.get("events", []))
            self.decisions.append(value)

    def accumulate_wait(self, now):
        elapsed = max(0.0, now - self.last_status_time)
        for robot in self.status.get("robots", {}).values():
            if str(robot.get("reason", "")).startswith("yield_to_"):
                self.wait_seconds += elapsed
        self.last_status_time = now
        return self.wait_seconds

    def snapshot(self):
        with self.lock:
            sim_time = rospy.get_time()
            sets = list(self.voxels.values())
            union = self.combined
            overlap = sum(map(len, sets))-len(union) if len(sets) == 2 else 0
            union_volume = len(union) * self.resolution ** 3
            total_distance = sum(self.distance.values())
            waiting = self.accumulate_wait(sim_time)
            return {
                "elapsed_sim_time_sec": max(0.0, sim_time - self.sim_start_time),
                "wall_elapsed_sec": (datetime.datetime.now(datetime.timezone.utc) - self.started_wall).total_seconds(),
                "union_voxels": len(union), "union_volume_m3": union_volume,
                "overlap_voxels": overlap,
                "overlap_ratio": overlap / len(union) if union else 0.0,
                "distance_total_m": total_distance,
                "distance_robot_1_m": self.distance.get("robot_1", 0.0),
                "distance_robot_2_m": self.distance.get("robot_2", 0.0),
                "new_volume_per_meter_m3": union_volume / total_distance if total_distance > 1e-9 else 0.0,
                "min_separation_m": self.min_separation,
                "waiting_seconds": waiting, "status_events": self.status_events,
                "reachable": self.status.get("reachable"),
                "known_cells": self.status.get("known_cells"), "frontiers": self.status.get("frontiers"),
            }

    def sample(self, _event=None):
        with self.lock:
            if self.finished or self.csv_file.closed:
                return
            row = self.snapshot()
            self.csv.writerow({key: ("" if value is None else value) for key, value in row.items()})
            self.csv_file.flush()
            self.sample_count += 1
            if self.cloud_file:
                for output in (self.index_file, self.trajectory, self.cloud_file):
                    output.flush()
            if len(self.names) == 2 and self.status.get("complete") and len(self.decisions) >= 2:
                self.finish_reason = "reachable_frontiers_exhausted"
                rospy.signal_shutdown(self.finish_reason)
            elif row["elapsed_sim_time_sec"] >= self.sim_budget:
                self.finish_reason = "sim_time_budget_reached"
                rospy.signal_shutdown(self.finish_reason)

    def finish(self):
        with self.lock:
            if self.finished or self.csv_file.closed:
                return
            self.finished = True
            final = self.snapshot()
            summary = dict(self.metadata)
            summary.update(final)
            summary.update({
                "finished_at_utc": datetime.datetime.now(datetime.timezone.utc).isoformat(),
                "finish_reason": self.finish_reason,
                "sample_count": self.sample_count,
                "observed_voxels_by_robot": {name: len(cells) for name, cells in self.voxels.items()},
                "status": self.status,
            })
            self.csv_file.close()
            if self.cloud_file:
                for fh in (self.index_file, self.trajectory, self.cloud_file):
                    fh.close()
                grid = self.map
                if grid is not None:
                    info = grid.info
                    np.savez_compressed(os.path.join(self.run_dir, "map.npz"),
                        occupancy=np.asarray(grid.data, dtype=np.int8).reshape(info.height,info.width),
                        resolution=info.resolution, origin=[info.origin.position.x, info.origin.position.y])
            if self.decisions:
                with open(os.path.join(self.run_dir, "team-status.json"), "x", encoding="utf-8") as output:
                    json.dump(self.decisions, output, ensure_ascii=False, separators=(",", ":"))
            with open(os.path.join(self.run_dir, "summary.json"), "w", encoding="utf-8") as output:
                json.dump(summary, output, ensure_ascii=False, indent=2, allow_nan=False)
                output.write("\n")
        rospy.loginfo("M4 Saved: %s", self.run_dir)


def main():
    rospy.init_node("multi_robot_metrics")
    metrics = Metrics()
    if rospy.get_param("~release_from_standby", False):
        metrics.release_from_standby()
    rospy.Timer(rospy.Duration(1.0 / metrics.sample_hz), metrics.sample)
    rospy.spin()


if __name__ == "__main__":
    main()
