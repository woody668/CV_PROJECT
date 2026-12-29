#!/usr/bin/env python3
"""Record a single robot's ROS topics without sending motion commands."""
import argparse
import csv
import datetime
import json
import os
from pathlib import Path
import signal
import subprocess
import sys


DEFAULT_TOPICS = [
    "/tf", "/tf_static", "/terrain_map", "/terrain_map_ext", "/sensor_scan",
    "/state_estimation_at_scan", "/path", "/selected_waypoint", "/tare_waypoint",
    "/robot_control/joy", "/robot_control/mode", "/robot_control/planner_velocity",
    "/chassis/pose_speed", "/sensor_coverage_planner/exploration_finish",
]
ROOT = Path.home() / ".ros" / "robot_exploration_records"


def timestamp():
    return datetime.datetime.now().astimezone().isoformat(timespec="seconds")


def write_json(path, data):
    path.write_text(json.dumps(data, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")


class Motion:
    """Integrate chassis feedback separately from the time spent in autonomous mode."""
    def __init__(self):
        self.previous = None
        self.seconds = self.gaps = self.moving = self.turning = self.distance = 0.0

    def sample(self, stamp, twist):
        if self.previous is not None:
            t, v, w = self.previous
            dt = stamp - t
            if dt > 0.5:
                self.gaps += dt
            elif dt > 0:
                self.seconds += dt
                if abs(v) > 0.01:
                    self.moving += dt
                if abs(w) > 0.02:
                    self.turning += dt
                self.distance += abs(v) * dt
        self.previous = (stamp, twist["linear"], twist["angular"])

    def summary(self):
        return dict(feedback_sec=round(self.seconds, 3), feedback_gap_sec=round(self.gaps, 3),
                    linear_motion_sec=round(self.moving, 3), turning_sec=round(self.turning, 3),
                    estimated_distance_m=round(self.distance, 3))


def summarize(folder):
    import rosbag

    metadata = json.loads((folder / "metadata.json").read_text(encoding="utf-8"))
    bags = sorted(folder.glob("*.bag"))
    if not bags:
        raise RuntimeError("No complete bag file found. If you see .bag.active, inspect the rosbag log.")
    counts = {}
    motion = Motion()
    single_points = 0
    topics = [metadata["odom_topic"], "/robot_control/mode", "/chassis/pose_speed", "/path"]
    with (folder / "timeline.csv").open("w", encoding="utf-8", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(["bag_time_sec", "topic", "mode", "x_m", "y_m", "z_m",
                         "linear_x_m_s", "angular_z_rad_s"])
        for path in bags:
            with rosbag.Bag(str(path)) as bag:
                for topic, info in bag.get_type_and_topic_info().topics.items():
                    counts[topic] = counts.get(topic, 0) + info.message_count
                motion.previous = None
                for topic, msg, stamp in bag.read_messages(topics=topics):
                    if topic == "/chassis/pose_speed":
                        twist = json.loads(msg.data).get("twist")
                        if twist:
                            motion.sample(stamp.to_sec(), twist)
                    elif topic == "/path":
                        single_points += len(msg.poses) == 1
                    elif topic == metadata["odom_topic"]:
                        p, v = msg.pose.pose.position, msg.twist.twist
                        writer.writerow([stamp.to_sec(), topic, "", p.x, p.y, p.z,
                                         v.linear.x, v.angular.z])
                    else:
                        writer.writerow([stamp.to_sec(), topic, msg.data, "", "", "", "", ""])
    summary = {"generated_at": timestamp(), "message_counts": counts, "single_point_paths": single_points,
               "missing_topics": [t for t in metadata["topics"] if t not in counts]}
    if motion.seconds:
        summary["motion"] = motion.summary()
    write_json(folder / "summary.json", summary)
    print("Summary: ", folder / "summary.json")
    print("Odometry and mode timeline: ", folder / "timeline.csv")


def main():
    parser = argparse.ArgumentParser(description="Read-only single-robot ROS recording")
    commands = parser.add_subparsers(dest="action", required=True)
    start = commands.add_parser("start", help="Start recording. Press Ctrl+C to stop")
    start.add_argument("--odom-topic", default="/state_estimation")
    start.add_argument("--cloud-topic", default="/registered_scan")
    start.add_argument("--topic", action="append", default=[], help="Additional topic (repeatable)")
    start.add_argument("--output-root", type=Path, default=ROOT)
    inspect = commands.add_parser("summary", help="Read a complete bag to regenerate the summary")
    inspect.add_argument("directory", type=Path)
    args = parser.parse_args()
    if args.action == "summary":
        summarize(args.directory)
        return

    topics = list(dict.fromkeys([args.odom_topic, args.cloud_topic] + DEFAULT_TOPICS + args.topic))
    args.output_root.mkdir(parents=True, exist_ok=True)
    folder = args.output_root / datetime.datetime.now().strftime("%Y%m%d_%H%M%S_%f")
    folder.mkdir()
    metadata = {"started_at": timestamp(), "odom_topic": args.odom_topic,
                "cloud_topic": args.cloud_topic, "topics": topics,
                "ros_master_uri": os.environ.get("ROS_MASTER_URI", "http://localhost:11311")}
    write_json(folder / "metadata.json", metadata)
    print("Recording directory: ", folder, flush=True)
    print("Recording. Press Ctrl+C to stop and summarize.", flush=True)
    # Wait for the writer itself, since the rosbag wrapper can exit first.
    from roslib.packages import find_node
    recorder = find_node("rosbag", "record")[0]
    process = subprocess.Popen([recorder, "-O", str(folder / "record.bag")] + topics,
                               start_new_session=True)
    try:
        code = process.wait()
    except KeyboardInterrupt:
        if process.poll() is None:
            process.send_signal(signal.SIGINT)
        try:
            code = process.wait(timeout=10)
        except subprocess.TimeoutExpired:
            process.kill()
            code = process.wait()
            active = folder / "record.bag.active"
            if active.exists():
                import rosbag
                import shutil
                recovered = folder / "recovered.bag"
                shutil.copyfile(active, recovered)
                with rosbag.Bag(str(recovered), "a", allow_unindexed=True) as bag:
                    for _ in bag.reindex():
                        pass
                metadata["recovered_from"] = active.name
                print("Recorder shutdown timed out. Reindex a copy and keep the original.", flush=True)
    metadata.update({"stopped_at": timestamp(), "rosbag_exit_code": code})
    write_json(folder / "metadata.json", metadata)
    if code not in (0, 130, -signal.SIGINT) and "recovered_from" not in metadata:
        raise RuntimeError("rosbag exited with code: {}".format(code))
    summarize(folder)


if __name__ == "__main__":
    try:
        main()
    except (OSError, RuntimeError, ValueError) as error:
        print("Recording failed: {}".format(error), file=sys.stderr)
        sys.exit(1)
