#!/usr/bin/env python3
"""Read-only Gazebo acceptance test. Simulator truth is used here, never by estimation."""
from collections import Counter, defaultdict
import json
import math
import threading
import time

from ego_planner.msg import Bspline
from gazebo_msgs.msg import ModelStates
from geometry_msgs.msg import Twist, Vector3
from nav_msgs.msg import Odometry
import numpy as np
import rospy
from sensor_msgs.msg import Image, PointCloud2, Range
from std_msgs.msg import Bool, Float64, UInt64


class Probe:
    def __init__(self):
        self.lock = threading.Lock()
        self.require_goal = rospy.get_param("~require_goal", False)
        self.counts = Counter()
        self.samples = defaultdict(list)
        self.started = {}
        self.scale = self.x = self.y = self.z = self.estimated_z = 0.
        self.estimated_x = self.estimated_y = 0.
        self.speed = self.max_lateral = 0.
        self.last_truth = self.last_odom = self.last_cloud = 0.
        self.prev_depth = self.prev_cloud = self.start_motion = None
        self.clearance = 10.
        self.airborne = False
        self.skipped = 0
        self.first_clock = self.first_wall = None
        self.subs = []
        for name, topic, cls in [
                ("rgb", "/camera/image_raw", Image), ("tof", "/oafd/range", Range),
                ("inverse", "/camera/depth", Image), ("raw", "/oafd/raw/points", PointCloud2),
                ("cloud", "/test_pcd", PointCloud2), ("odom", "/visual_slam/odom", Odometry),
                ("spline", "/planning/bspline", Bspline), ("pd", "/PDctrl_result", Vector3),
                ("velocity", "/cmd_vel", Twist), ("scale", "/oafd/scale", Float64),
                ("flight", "/oafd/airborne", Bool), ("truth", "/gazebo/model_states", ModelStates),
                ("skipped", "/midas/skipped_frames", UInt64), ("inference_ms", "/midas/inference_ms", Float64),
                ("cloud_ms", "/mapper/latency_ms", Float64),
                ("sensor_age_ms", "/planner_ctrl/sensor_age_ms", Float64)]:
            self.subs.append(rospy.Subscriber(topic, cls, self.receive, name,
                                              queue_size=1, buff_size=2**23))

    def receive(self, msg, name):
        with self.lock:
            self._record(msg, name)

    def _record(self, msg, name):
        if name == "truth":
            if "oafd_drone" not in msg.name:
                return
            index = msg.name.index("oafd_drone")
            p, v = msg.pose[index].position, msg.twist[index].linear
            self.x, self.y, self.z = p.x, p.y, p.z
            self.speed = math.sqrt(v.x**2 + v.y**2 + v.z**2)
            self.max_lateral = max(self.max_lateral, abs(p.y))
            self.last_truth = time.monotonic()
            # Signed margin to the test column, subtracting the hull's circumscribed radius.
            gap = math.hypot(max(abs(p.x - 1.65) - .16, 0), max(abs(p.y - .06) - .21, 0))
            self.clearance = min(self.clearance, gap - math.hypot(.095, .095))
            return
        if name == "flight":
            self.airborne = msg.data
        elif name == "scale":
            self.scale = msg.data
        elif name == "odom":
            if msg.header.frame_id != "world":
                return
            p = msg.pose.pose.position
            self.estimated_x, self.estimated_y, self.estimated_z = p.x, p.y, p.z
            self.last_odom = msg.header.stamp.to_sec()
        elif name == "velocity":
            if abs(msg.linear.x) + abs(msg.linear.y) + abs(msg.linear.z) <= .001:
                return
            if self.start_motion is None:
                self.start_motion = rospy.get_time()
        elif name == "tof":
            if not msg.min_range <= msg.range < msg.max_range:
                return
        elif name == "cloud":
            if not msg.width or msg.header.frame_id != "world":
                return
            self.last_cloud = msg.header.stamp.to_sec()
            now = time.monotonic()
            if self.prev_cloud:
                self.samples["cloud_gap_wall_ms"].append(1000. * (now - self.prev_cloud))
            self.prev_cloud = now
        elif name == "skipped":
            self.skipped = msg.data
        elif name.endswith("_ms"):
            self.samples[name].append(msg.data)
        if name == "inverse":
            now = time.monotonic()
            if self.first_clock is None:
                self.first_wall = now
                self.first_clock = rospy.get_time()
            else:
                self.samples["depth_gap_wall_ms"].append(1000. * (now - self.prev_depth))
            self.prev_depth = now
        if name not in self.started:
            self.started[name] = time.monotonic()
        self.counts[name] += 1

    def passed(self):
        with self.lock:
            return self._passed()

    def _passed(self):
        now = rospy.get_time()
        running = (self.airborne and self.scale > 0 and abs(self.estimated_z - self.z) < .15
                and time.monotonic() - self.last_truth < .5
                and 0 <= now - self.last_cloud < .5 and 0 <= now - self.last_odom < .5
                and min(self.counts[k] for k in ("rgb", "tof", "inverse", "raw", "cloud", "odom")) >= 10
                and self.counts["spline"] and self.counts["pd"] >= 10 and self.counts["velocity"] >= 10
                and len(self.samples["sensor_age_ms"]) > 5 and self.clearance > 0
                and math.hypot(self.estimated_x - self.x, self.estimated_y - self.y) < .25)
        if self.require_goal:
            return (running and math.hypot(self.x - 3., self.y) < .20
                    and abs(self.z - 1.) < .15 and self.speed < .08)
        return running and math.hypot(self.x, self.y) > .05

    def report(self):
        with self.lock:
            return self._report()

    def _report(self):
        result = {"check": "goal" if self.require_goal else "startup",
                  "counts": dict(self.counts), "scale": self.scale, "xyz": [self.x, self.y, self.z],
                  "estimated_xy": [self.estimated_x, self.estimated_y], "speed_mps": self.speed,
                  "max_lateral_m": self.max_lateral, "goal_error_xy_m": math.hypot(self.x - 3., self.y),
                  "estimated_z": self.estimated_z, "min_column_margin_m": self.clearance,
                  "midas_skipped": self.skipped}
        if self.start_motion is not None:
            result["motion_sim_seconds"] = rospy.get_time() - self.start_motion
        if self.samples["cloud_gap_wall_ms"]:
            result["max_cloud_gap_wall_ms"] = max(self.samples["cloud_gap_wall_ms"])
        if self.first_wall is not None:
            wall = max(1e-3, time.monotonic() - self.first_wall)
            result["sim_seconds_per_wall_second"] = (rospy.get_time() - self.first_clock) / wall
        for stream in ("rgb", "inverse", "cloud", "odom"):
            if self.counts[stream] >= 2:
                elapsed = time.monotonic() - self.started[stream]
                key = "depth" if stream == "inverse" else stream
                result[key + "_hz_wall"] = (self.counts[stream] - 1) / max(.001, elapsed)
        for key, values in list(self.samples.items()):
            if values:
                result[key + "_p50_p95"] = np.percentile(values[:], [50, 95]).round(2).tolist()
        return json.dumps(result, sort_keys=True)


if __name__ == "__main__":
    rospy.init_node("check_experiment", anonymous=True)
    if not rospy.get_param("/use_sim_time", False):
        raise RuntimeError("Only run this probe with the default Gazebo experiment")
    probe = Probe()
    deadline = time.monotonic() + rospy.get_param("~timeout", 120.)
    next_log = time.monotonic() + 10.
    stable = None
    while not rospy.is_shutdown() and time.monotonic() < deadline:
        if probe.passed():
            stable = rospy.get_time() if stable is None else stable
            if rospy.get_time() - stable >= .5:
                print("PASS", probe.report())
                break
        else:
            stable = None
        if time.monotonic() >= next_log:
            print("PROGRESS", probe.report(), flush=True)
            next_log += 10
        time.sleep(.1)
    else:
        print("FAIL", probe.report())
        raise SystemExit(1)
