#!/usr/bin/env python3
"""Record isolated benchmark metrics from simulation truth and ROS estimation."""

import csv
from functools import partial
import json
import math
from pathlib import Path
import time

from builtin_interfaces.msg import Time as TimeMessage
from nav_msgs.msg import OccupancyGrid, Odometry
import numpy as np
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from ros_gz_interfaces.msg import Contacts

from multi_robot_coordination.benchmark import map_metrics, office_reference, project_to_reference
from multi_robot_coordination.fusion import align_geometry
from multi_robot_exploration.map_geometry import MapGeometry


def seconds(stamp):
    return stamp.sec + stamp.nanosec / 1e9


class Evaluator(Node):
    def __init__(self):
        super().__init__("trial_evaluator")
        robots = self.declare_parameter("robots", ["robot1", "robot2"]).value
        xs = self.declare_parameter("spawn_x", [-3.0, 1.0]).value
        ys = self.declare_parameter("spawn_y", [-2.0, 2.6]).value
        yaws = self.declare_parameter("spawn_yaw", [0.0, 0.0]).value
        self.spawns = dict(zip(robots, zip(xs, ys, yaws, strict=True), strict=True))
        self.output = Path(self.declare_parameter("output_dir", "").value)
        self.xx, self.yy, self.occupied = office_reference(self.declare_parameter("world_file", "").value)
        self.target = self.declare_parameter("coverage_target_pct", 45.0).value
        self.started = self.finished = self.wall_start = self.wall_end = None
        self.maps = {}
        self.poses = {name: [] for name in robots}
        self.odom = {name: [] for name in robots}
        self.initial_truth = {}
        self.contact_sources = {name: set() for name in robots}
        self.last_collision = {}
        self.collisions = []
        self.unidentified_contacts = 0
        self.samples = []
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(TimeMessage, "/evaluation/start", self.start, latched)
        self.create_subscription(TimeMessage, "/evaluation/stop", self.stop, latched)
        for name in robots:
            self.create_subscription(
                OccupancyGrid, f"/{name}/map", partial(self.on_map, name), latched,
            )
            for topic, sink in (
                (f"/evaluation/{name}/truth", self.poses), (f"/{name}/odom", self.odom),
            ):
                self.create_subscription(
                    Odometry, topic, partial(self.on_pose, name, sink), qos_profile_sensor_data,
                )
            for index in range(5):
                self.create_subscription(
                    Contacts, f"/evaluation/{name}/contact_{index}", partial(self.on_contact, name, index),
                    qos_profile_sensor_data,
                )
        self.create_timer(0.15, self.tick, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def on_map(self, name, message):
        info = message.info
        if min(info.width, info.height) < 1 or len(message.data) != info.width * info.height:
            return
        point, rotation = info.origin.position, info.origin.orientation
        yaw = math.atan2(2 * (rotation.w * rotation.z + rotation.x * rotation.y),
                         1 - 2 * (rotation.y ** 2 + rotation.z ** 2))
        geometry = align_geometry(MapGeometry(point.x, point.y, yaw, info.resolution), self.spawns[name])
        self.maps[name] = project_to_reference(
            np.asarray(message.data, dtype=np.int8).reshape(info.height, info.width),
            geometry.resolution, (geometry.x, geometry.y, geometry.yaw), self.xx, self.yy,
        )

    def on_pose(self, name, sink, msg):
        point = msg.pose.pose.position
        stamp = seconds(msg.header.stamp)
        if sink is self.poses:
            self.initial_truth.setdefault(name, (point.x, point.y))
        if not sink[name] or stamp > sink[name][-1][0]:
            sink[name].append((stamp, point.x, point.y))

    def on_contact(self, name, index, msg):
        self.contact_sources[name].add(index)
        if self.started is None or self.finished is not None:
            return
        sim_time = self.get_clock().now().nanoseconds / 1e9
        for contact in msg.contacts:
            first, second = (contact.collision1.name.split("::"), contact.collision2.name.split("::"))
            if "floor" in first or "floor" in second:
                continue
            first_robot = name in first
            second_robot = name in second
            if first_robot and second_robot:
                continue
            if first_robot == second_robot:
                self.unidentified_contacts += 1
                continue
            other = second if first_robot else first
            if other[0] == "phase1_office":
                other = other[1:]
            pair = tuple(sorted((name, other[0])))
            if sim_time - self.last_collision.get(pair, -1.0) >= 0.5:
                self.collisions.append((sim_time, *pair))
            self.last_collision[pair] = sim_time

    def start(self, stamp):
        if self.started is None:
            self.started = seconds(stamp)
            self.wall_start = time.monotonic()
            self.sample(self.started)

    def sample(self, now):
        if self.started is None or len(self.maps) != len(self.spawns):
            return
        self.samples.append({"sim_s": now - self.started, **map_metrics(list(self.maps.values()), self.occupied)})

    def tick(self):
        if self.started is None or self.finished is not None:
            return
        now = self.get_clock().now().nanoseconds / 1e9
        if not self.samples or now - self.started - self.samples[-1]["sim_s"] >= 1.0:
            self.sample(now)

    def stop(self, stamp):
        if self.finished is not None or self.started is None:
            return
        self.finished = seconds(stamp)
        self.wall_end = time.monotonic()
        self.sample(self.finished)
        self.save()

    def pose_metrics(self, name):
        truth = np.asarray(self.poses[name]).reshape(-1, 3)
        odom = np.asarray(self.odom[name]).reshape(-1, 3)
        if len(truth) < 2 or len(odom) < 2 or name not in self.initial_truth:
            return {"distance_m": None, "odom_rmse_m": None, "truth_samples": len(truth)}
        x, y, yaw = self.spawns[name]
        start_error = math.dist((x, y), self.initial_truth[name])
        # Verify that the truth publisher really uses world coordinates.
        if start_error > 0.25:
            return {"distance_m": None, "odom_rmse_m": None, "truth_samples": len(truth),
                    "truth_at_spawn_error_m": start_error}
        valid = (truth[:, 0] >= self.started) & (truth[:, 0] <= self.finished)
        path = truth[valid]
        distance = float(np.linalg.norm(np.diff(path[:, 1:], axis=0), axis=1).sum())
        c, s = math.cos(yaw), math.sin(yaw)
        indices = np.searchsorted(truth[:, 0], odom[:, 0]).clip(1, len(truth) - 1)
        t = odom[:, 0]
        bracketed = ((t >= self.started) & (t <= self.finished)
                     & (t >= truth[indices - 1, 0]) & (t <= truth[indices, 0])
                     & (truth[indices, 0] - truth[indices - 1, 0] <= 0.40))
        tx = np.interp(t[bracketed], truth[:, 0], truth[:, 1])
        ty = np.interp(t[bracketed], truth[:, 0], truth[:, 2])
        ex = x + c * odom[bracketed, 1] - s * odom[bracketed, 2] - tx
        ey = y + s * odom[bracketed, 1] + c * odom[bracketed, 2] - ty
        return {
            "distance_m": distance, "odom_rmse_m": float(np.sqrt(np.mean(ex ** 2 + ey ** 2))) if len(ex) else None,
            "truth_samples": len(path), "truth_at_spawn_error_m": start_error,
            "odom_truth_pairs": len(ex),
        }

    def save(self):
        if not self.samples:
            raise RuntimeError("No valid coverage samples were captured")
        self.output.mkdir(parents=True, exist_ok=True)
        wall = self.wall_end - self.wall_start
        extent = self.finished - self.started
        covered = next((row["sim_s"] for row in self.samples if row["coverage_pct"] >= self.target), None)
        sources = {name: sorted(sensors) for name, sensors in self.contact_sources.items()}
        metrics = {
            **self.samples[-1], "initial_coverage_pct": self.samples[0]["coverage_pct"],
            "coverage_target_pct": self.target, "time_to_coverage_sim_s": covered,
            "elapsed_sim_s": extent, "elapsed_wall_s": wall, "real_time_factor": extent / wall,
            "wall_start_monotonic": self.wall_start, "wall_stop_monotonic": self.wall_end,
            "robots": {name: self.pose_metrics(name) for name in self.spawns},
            "collision_events": len(self.collisions) if all(sources.values()) and not self.unidentified_contacts else None,
            "contact_sources": sources, "unidentified_contact_samples": self.unidentified_contacts,
        }
        with (self.output / "coverage.csv").open("w") as file:
            writer = csv.DictWriter(file, fieldnames=list(self.samples[0]))
            writer.writeheader()
            writer.writerows(self.samples)
        with (self.output / "ground-truth.csv").open("w") as file:
            writer = csv.writer(file)
            writer.writerow(("robot", "sim_s", "x", "y"))
            for name, poses in self.poses.items():
                writer.writerows((name, *value) for value in poses)
        with (self.output / "contacts.csv").open("w") as file:
            writer = csv.writer(file)
            writer.writerow(("sim_s", "model_a", "model_b"))
            writer.writerows(self.collisions)
        (self.output / "metrics.json").write_text(json.dumps(metrics, indent=2) + "\n")


def main():
    rclpy.init()
    node = Evaluator()
    try:
        rclpy.spin(node)
    except (ExternalShutdownException, KeyboardInterrupt):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
