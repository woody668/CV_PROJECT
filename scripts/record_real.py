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


def summarize(folder):
    import rosbag

    metadata = json.loads((folder / "metadata.json").read_text(encoding="utf-8"))
    bags = sorted(folder.glob("*.bag"))
    if not bags:
        raise RuntimeError("未找到完整 bag 文件；如有 .bag.active，请先检查 rosbag 日志。")
    counts = {}
    with (folder / "timeline.csv").open("w", encoding="utf-8", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(["bag_time_sec", "topic", "mode", "x_m", "y_m", "z_m",
                         "linear_x_m_s", "angular_z_rad_s"])
        for path in bags:
            with rosbag.Bag(str(path)) as bag:
                for topic, info in bag.get_type_and_topic_info().topics.items():
                    counts[topic] = counts.get(topic, 0) + info.message_count
                for topic, msg, stamp in bag.read_messages(topics=[metadata["odom_topic"], "/robot_control/mode"]):
                    if topic == metadata["odom_topic"]:
                        p, v = msg.pose.pose.position, msg.twist.twist
                        writer.writerow([stamp.to_sec(), topic, "", p.x, p.y, p.z,
                                         v.linear.x, v.angular.z])
                    else:
                        writer.writerow([stamp.to_sec(), topic, msg.data, "", "", "", "", ""])
    write_json(folder / "summary.json", {"generated_at": timestamp(), "message_counts": counts,
                                          "missing_topics": [t for t in metadata["topics"] if t not in counts]})
    print("记录汇总：", folder / "summary.json")
    print("里程计与模式时间表：", folder / "timeline.csv")


def main():
    parser = argparse.ArgumentParser(description="单车只读 ROS 数据记录")
    commands = parser.add_subparsers(dest="action", required=True)
    start = commands.add_parser("start", help="开始记录；在当前终端按 Ctrl+C 停止")
    start.add_argument("--odom-topic", default="/state_estimation")
    start.add_argument("--cloud-topic", default="/registered_scan")
    start.add_argument("--topic", action="append", default=[], help="可重复指定额外话题")
    start.add_argument("--output-root", type=Path, default=ROOT)
    inspect = commands.add_parser("summary", help="从完整 bag 重新生成汇总")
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
    print("记录目录：", folder, flush=True)
    print("正在记录；按 Ctrl+C 停止并生成汇总。", flush=True)
    process = subprocess.Popen(["rosbag", "record", "-O", str(folder / "record.bag")] + topics,
                               start_new_session=True)
    try:
        code = process.wait()
    except KeyboardInterrupt:
        os.killpg(process.pid, signal.SIGINT)
        code = process.wait()
    metadata.update({"stopped_at": timestamp(), "rosbag_exit_code": code})
    write_json(folder / "metadata.json", metadata)
    if code not in (0, 130, -signal.SIGINT):
        raise RuntimeError("rosbag 异常退出，退出码：{}".format(code))
    summarize(folder)


if __name__ == "__main__":
    try:
        main()
    except (OSError, RuntimeError, ValueError) as error:
        print("记录失败：{}".format(error), file=sys.stderr)
        sys.exit(1)
