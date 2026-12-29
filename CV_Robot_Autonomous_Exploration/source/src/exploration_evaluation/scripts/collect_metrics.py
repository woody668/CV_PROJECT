#!/usr/bin/env python3

import csv
import datetime
import json
import math
import os
import re
import threading

import rospy
from std_msgs.msg import Bool, Float32


class ExplorationMetricsCollector:
    def __init__(self):
        self.lock = threading.Lock()
        self.values = {
            "explored_volume_m3": None,
            "travel_distance_m": None,
            "planner_runtime_sec": None,
            "elapsed_sim_time_sec": None,
            "exploration_finished": False,
        }
        self.samples = 0
        self.started_at = datetime.datetime.now(datetime.timezone.utc)
        self.target_volume_m3 = self._read_target_volume()
        self.target_volume_time_sec = None
        self.completion_time_sec = None

        self.run_id = rospy.get_param("~run_id", "")
        if not self.run_id:
            self.run_id = self.started_at.strftime("run-%Y%m%dT%H%M%SZ")
        if not re.fullmatch(r"[A-Za-z0-9_.-]+", self.run_id):
            raise ValueError("~run_id allows only letters, digits, periods, underscores and hyphens")

        self.scenario = rospy.get_param("~scenario", "unspecified")
        self.method = rospy.get_param("~method", "tare")
        self.random_seed = rospy.get_param("~random_seed", "")
        self.adev_commit = rospy.get_param("~adev_commit", "")
        self.tare_commit = rospy.get_param("~tare_commit", "")
        self.sample_rate_hz = float(rospy.get_param("~sample_rate_hz", 1.0))
        self.wall_time_budget_sec = float(rospy.get_param("~wall_time_budget_sec", 600.0))
        if not math.isfinite(self.wall_time_budget_sec) or self.wall_time_budget_sec <= 0:
            raise ValueError("~wall_time_budget_sec must exceed 0 and be finite")
        if not math.isfinite(self.sample_rate_hz) or self.sample_rate_hz <= 0:
            raise ValueError("~sample_rate_hz must exceed 0 and be finite")

        base_dir = os.path.expanduser(
            rospy.get_param("~output_dir", "~/.ros/exploration_evaluation")
        )
        self.run_dir = os.path.join(base_dir, self.run_id)
        os.makedirs(base_dir, exist_ok=True)
        os.makedirs(self.run_dir, exist_ok=False)

        self.csv_path = os.path.join(self.run_dir, "timeseries.csv")
        self.summary_path = os.path.join(self.run_dir, "summary.json")
        self.metadata = {
            "run_id": self.run_id,
            "scenario": self.scenario,
            "method": self.method,
            "random_seed_label": self.random_seed,
            "planner_seed_controlled": False,
            "adev_commit": self.adev_commit,
            "tare_commit": self.tare_commit,
            "started_at_utc": self.started_at.isoformat(),
            "target_volume_m3": self.target_volume_m3,
            "wall_time_budget_sec": self.wall_time_budget_sec,
            "topics": {
                "explored_volume": rospy.get_param("~explored_volume_topic", "/explored_volume"),
                "travel_distance": rospy.get_param("~travel_distance_topic", "/traveling_distance"),
                "planner_runtime": rospy.get_param("~planner_runtime_topic", "/runtime"),
                "elapsed_sim_time": rospy.get_param("~elapsed_sim_time_topic", "/time_duration"),
                "exploration_finished": rospy.get_param("~exploration_finished_topic", "/sensor_coverage_planner/exploration_finish"),
            },
        }

        self.csv_file = open(self.csv_path, "w", newline="", encoding="utf-8")
        self.writer = csv.DictWriter(
            self.csv_file,
            fieldnames=[
                "elapsed_sim_time_sec",
                "explored_volume_m3",
                "travel_distance_m",
                "planner_runtime_sec",
                "exploration_finished",
            ],
        )
        self.writer.writeheader()
        self.csv_file.flush()

        rospy.Subscriber(
            self.metadata["topics"]["explored_volume"], Float32,
            self._float_callback, callback_args="explored_volume_m3", queue_size=10
        )
        rospy.Subscriber(
            self.metadata["topics"]["travel_distance"], Float32,
            self._float_callback, callback_args="travel_distance_m", queue_size=10
        )
        rospy.Subscriber(
            self.metadata["topics"]["planner_runtime"], Float32,
            self._float_callback, callback_args="planner_runtime_sec", queue_size=10
        )
        rospy.Subscriber(
            self.metadata["topics"]["elapsed_sim_time"], Float32,
            self._float_callback, callback_args="elapsed_sim_time_sec", queue_size=10
        )
        rospy.Subscriber(
            self.metadata["topics"]["exploration_finished"], Bool,
            self._finish_callback, queue_size=10
        )
        rospy.on_shutdown(self._finish)
        rospy.loginfo("Evaluation directory: %s", self.run_dir)

    @staticmethod
    def _read_target_volume():
        value = rospy.get_param("~target_volume_m3", None)
        if value is None or value == "":
            return None
        value = float(value)
        if not math.isfinite(value) or value <= 0:
            raise ValueError("~target_volume_m3 must exceed 0 and be finite")
        return value

    def _float_callback(self, message, field):
        value = float(message.data)
        if not math.isfinite(value):
            return
        with self.lock:
            self.values[field] = value
            elapsed_time = self.values["elapsed_sim_time_sec"]
            if (self.target_volume_m3 is not None
                    and self.values["explored_volume_m3"] is not None
                    and self.values["explored_volume_m3"] >= self.target_volume_m3
                    and self.target_volume_time_sec is None
                    and elapsed_time is not None):
                self.target_volume_time_sec = elapsed_time
            if (field == "elapsed_sim_time_sec"
                    and self.values["exploration_finished"]
                    and self.completion_time_sec is None):
                self.completion_time_sec = value

    def _finish_callback(self, message):
        with self.lock:
            self.values["exploration_finished"] = bool(message.data)
            if message.data and self.completion_time_sec is None:
                self.completion_time_sec = self.values["elapsed_sim_time_sec"]

    def sample(self):
        with self.lock:
            row = dict(self.values)
            if row["elapsed_sim_time_sec"] is None:
                return
            self.writer.writerow({
                "elapsed_sim_time_sec": row["elapsed_sim_time_sec"],
                "explored_volume_m3": row["explored_volume_m3"],
                "travel_distance_m": row["travel_distance_m"],
                "planner_runtime_sec": row["planner_runtime_sec"],
                "exploration_finished": str(row["exploration_finished"]).lower(),
            })
            self.csv_file.flush()
            self.samples += 1

    def _finish(self):
        with self.lock:
            final_values = dict(self.values)
            finished_at = datetime.datetime.now(datetime.timezone.utc)
            summary = dict(self.metadata)
            summary.update(final_values)
            summary.update({
                "finished_at_utc": finished_at.isoformat(),
                "wall_duration_sec": (finished_at - self.started_at).total_seconds(),
                "sample_count": self.samples,
                "completion_time_sec": self.completion_time_sec,
                "time_to_target_volume_sec": self.target_volume_time_sec,
                "timeseries_file": "timeseries.csv",
                "interpretation": {
                    "explored_volume_m3": "Observed voxel volume reported by the upstream mapper, in cubic meters.",
                    "planner_runtime_sec": "TARE reports planning time.",
                    "completion_time_sec": "On receipt of /exploration_finish=true use simulation elapsed time.",
                },
            })
            self.csv_file.close()
            with open(self.summary_path, "w", encoding="utf-8") as output:
                json.dump(summary, output, ensure_ascii=False, indent=2, allow_nan=False)
                output.write("\n")
        rospy.loginfo("Saved metrics: %s", self.run_dir)


def main():
    rospy.init_node("exploration_metrics_collector")
    collector = ExplorationMetricsCollector()
    rate = rospy.Rate(collector.sample_rate_hz)
    while not rospy.is_shutdown():
        collector.sample()
        rate.sleep()


if __name__ == "__main__":
    main()