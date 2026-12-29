#!/usr/bin/env python3
"""Run repeatable isolation checks against the live M1 Garage simulation."""

import argparse
import asyncio
import json
import math
import time
from collections import deque

import rosnode
import rospy
import tf
import websockets
from gazebo_msgs.srv import GetWorldProperties
from nav_msgs.msg import Odometry, Path
from sensor_msgs import point_cloud2
from sensor_msgs.msg import CameraInfo, PointCloud2


ROBOTS = ("robot_1", "robot_2")
VOXEL_SIZE = 0.15


class M1Check:
    def __init__(self):
        self.odometry = {robot: deque(maxlen=100) for robot in ROBOTS}
        self.scans = {robot: None for robot in ROBOTS}
        self.paths = {robot: None for robot in ROBOTS}
        self.camera_messages = {robot: 0 for robot in ROBOTS}
        self.connections = {}

        for robot in ROBOTS:
            rospy.Subscriber(
                f"/{robot}/state_estimation",
                Odometry,
                lambda message, name=robot: self.odometry[name].append(message),
            )
            rospy.Subscriber(
                f"/{robot}/registered_scan",
                PointCloud2,
                lambda message, name=robot: self.scans.__setitem__(name, message),
            )
            rospy.Subscriber(
                f"/{robot}/path",
                Path,
                lambda message, name=robot: self.paths.__setitem__(name, message),
            )
            rospy.Subscriber(
                f"/{robot}/camera/camera_info",
                CameraInfo,
                lambda _message, name=robot: self._camera_received(name),
            )

        self.transform_listener = tf.TransformListener()

    def _camera_received(self, robot):
        self.camera_messages[robot] += 1

    async def wait_for(self, predicate, timeout=20):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if predicate():
                return
            await asyncio.sleep(0.05)
        raise RuntimeError(f"Timed out waiting for acceptance criteria ({timeout}  s)")

    def state(self, robot):
        message = self.odometry[robot][-1]
        position = message.pose.pose.position
        orientation = message.pose.pose.orientation
        yaw = math.atan2(
            2 * (orientation.w * orientation.z + orientation.x * orientation.y),
            1 - 2 * (orientation.y * orientation.y + orientation.z * orientation.z),
        )
        return {
            "stamp": message.header.stamp.to_sec(),
            "x": position.x,
            "y": position.y,
            "z": position.z,
            "yaw": yaw,
            "vx": message.twist.twist.linear.x,
            "wz": message.twist.twist.angular.z,
        }

    async def connect(self):
        for robot, port in (("robot_1", 8771), ("robot_2", 8772)):
            self.connections[robot] = await websockets.connect(f"ws://127.0.0.1:{port}")

    async def close(self):
        for connection in self.connections.values():
            await connection.close()

    async def send(self, robot, operation, **fields):
        connection = self.connections[robot]
        await connection.send(json.dumps({"op": operation, **fields}))
        reply = json.loads(await asyncio.wait_for(connection.recv(), timeout=8))
        if not reply["ok"]:
            raise RuntimeError(f"{robot} request {operation} failed: {reply}")
        return reply

    def tf_frames(self, robot):
        frames = {}
        for frame in ("sensor", "vehicle", "camera", "lidar", "sensor_at_scan"):
            full_frame = f"{robot}/{frame}"
            self.transform_listener.waitForTransform(
                "map", full_frame, rospy.Time(0), rospy.Duration(4)
            )
            translation, _rotation = self.transform_listener.lookupTransform(
                "map", full_frame, rospy.Time(0)
            )
            frames[frame] = list(translation)
        return frames

    def scan_voxels(self, robot, origin):
        message = self.scans[robot]
        if message.header.frame_id != "map":
            raise RuntimeError(
                f"{robot} Expected registered cloud frame map, got  {message.header.frame_id}"
            )

        points = point_cloud2.read_points(
            message, field_names=("x", "y", "z"), skip_nans=True
        )
        return {
            (
                round(x / VOXEL_SIZE),
                round(y / VOXEL_SIZE),
                round(z / VOXEL_SIZE),
            )
            for x, y, z in points
            if 0.1 < z < 3
            and math.hypot(x - origin["x"], y - origin["y"]) > 0.7
        }

    async def navigate(self, robot, distance):
        start = self.state(robot)
        goal = {"x": start["x"] + distance, "y": start["y"]}
        await self.send(robot, "navigate", **goal)
        await self.wait_for(
            lambda: self.paths[robot] is not None
            and len(self.paths[robot].poses) > 1,
            timeout=12,
        )
        await self.wait_for(
            lambda: math.hypot(
                self.state(robot)["x"] - goal["x"],
                self.state(robot)["y"] - goal["y"],
            )
            < 0.35,
            timeout=30,
        )
        return {
            "robot": robot,
            "start": start,
            "goal": goal,
            "end": self.state(robot),
            "path_poses": len(self.paths[robot].poses),
        }

    async def manual_motion(self, robot, other, level, seconds):
        def displacement(first, second):
            return math.hypot(first["x"] - second["x"], first["y"] - second["y"])

        await self.send(robot, "acquire")
        await self.wait_for(
            lambda: abs(self.state(robot)["vx"]) < 0.02
            and abs(self.state(robot)["wz"]) < 0.02,
            timeout=6,
        )
        controlled_before = self.state(robot)
        other_before = self.state(other)

        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            await self.send(robot, "drive", forward=level, turn=0.0)
            await asyncio.sleep(0.08)

        await self.send(robot, "stop")
        await self.send(robot, "release")
        await self.wait_for(
            lambda: abs(self.state(robot)["vx"]) < 0.02
            and abs(self.state(robot)["wz"]) < 0.02,
            timeout=6,
        )

        result = {
            "robot": robot,
            "controlled_delta_m": displacement(controlled_before, self.state(robot)),
            "other": other,
            "other_delta_m": displacement(other_before, self.state(other)),
            "path_poses": len(self.paths[robot].poses),
        }
        if result["controlled_delta_m"] < 0.15:
            raise RuntimeError(f"{robot} Insufficient manual travel: {result}")
        if result["other_delta_m"] > 0.03:
            raise RuntimeError(f"{other} moved while the other robot was under control: {result}")
        if result["path_poses"] < 2:
            raise RuntimeError(f"{robot} No valid local path: {result}")
        return result


async def run_checks(args):
    rospy.init_node("verify_multi_robot_m1", anonymous=True, disable_signals=True)
    check = M1Check()
    rospy.wait_for_service("/gazebo/get_world_properties", timeout=10)

    gazebo_nodes = [name for name in rosnode.get_node_names() if name == "/gazebo"]
    if len(gazebo_nodes) != 1:
        raise RuntimeError(f"Expected one Gazebo server, found: {gazebo_nodes}")

    get_world = rospy.ServiceProxy("/gazebo/get_world_properties", GetWorldProperties)
    models = set(get_world().model_names)
    required_models = {
        "garage",
        "robot_1_robot",
        "robot_2_robot",
        "robot_1_lidar",
        "robot_2_lidar",
        "robot_1_camera",
        "robot_2_camera",
    }
    missing_models = required_models - models
    if missing_models:
        raise RuntimeError(f"Gazebo missing model: {sorted(missing_models)}")

    await check.wait_for(
        lambda: all(
            check.odometry[robot]
            and check.scans[robot] is not None
            and check.paths[robot] is not None
            and check.camera_messages[robot] > 0
            for robot in ROBOTS
        ),
        timeout=30,
    )
    await check.connect()

    try:
        initial_states = {robot: check.state(robot) for robot in ROBOTS}
        frames = {robot: check.tf_frames(robot) for robot in ROBOTS}
        scans = {
            robot: check.scan_voxels(robot, initial_states[robot]) for robot in ROBOTS
        }
        shared_voxels = len(scans["robot_1"] & scans["robot_2"])
        smaller_scan = min(len(scans[robot]) for robot in ROBOTS)
        overlap = {
            "robot_1_voxels": len(scans["robot_1"]),
            "robot_2_voxels": len(scans["robot_2"]),
            "shared_voxels": shared_voxels,
            "shared_fraction_of_smaller": shared_voxels / max(1, smaller_scan),
            "voxel_size_m": VOXEL_SIZE,
        }
        if overlap["shared_fraction_of_smaller"] < args.min_scan_overlap:
            raise RuntimeError(f"Insufficient static surface overlap: {overlap}")

        navigation = [
            await check.navigate(robot, args.navigation_distance) for robot in ROBOTS
        ]
        for robot in ROBOTS:
            await check.send(robot, "standby")
        await check.wait_for(
            lambda: all(
                abs(check.state(robot)["vx"]) < 0.02
                and abs(check.state(robot)["wz"]) < 0.02
                for robot in ROBOTS
            ),
            timeout=10,
        )
        await asyncio.sleep(0.5)
        motion = [
            await check.manual_motion("robot_1", "robot_2", args.motion_level, args.motion_seconds),
            await check.manual_motion("robot_2", "robot_1", args.motion_level, args.motion_seconds),
        ]

        result = {
            "gazebo_server_nodes": gazebo_nodes,
            "models": sorted(required_models),
            "initial_states": initial_states,
            "tf_frames": frames,
            "camera_info_messages": check.camera_messages,
            "registered_scan": {
                robot: {
                    "frame": check.scans[robot].header.frame_id,
                    "points": check.scans[robot].width * check.scans[robot].height,
                }
                for robot in ROBOTS
            },
            "static_surface_overlap": overlap,
            "independent_navigation": navigation,
            "independent_motion": motion,
        }
        print(json.dumps(result, indent=2))
        if args.output:
            with open(args.output, "w", encoding="utf-8") as output_file:
                json.dump(result, output_file, indent=2)
    finally:
        await check.close()


def parse_args():
    parser = argparse.ArgumentParser(description="Check Garage M1 two-robot isolation")
    parser.add_argument("--motion-level", type=float, default=0.5)
    parser.add_argument("--motion-seconds", type=float, default=1.5)
    parser.add_argument("--navigation-distance", type=float, default=1.0)
    parser.add_argument("--min-scan-overlap", type=float, default=0.25)
    parser.add_argument("--output", default="")
    return parser.parse_args()


if __name__ == "__main__":
    asyncio.run(run_checks(parse_args()))
