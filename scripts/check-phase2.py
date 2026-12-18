#!/usr/bin/env python3
"""Verify online SLAM and a Nav2 FollowWaypoints goal in the Phase 1 office."""

import argparse
import csv
import math
from pathlib import Path
import time

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from lifecycle_msgs.msg import State
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import FollowWaypoints
from nav_msgs.msg import OccupancyGrid, Path as NavPath
import numpy as np
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener


WAYPOINTS = ((0.90, 0.0, 0.0), (0.95, 1.15, math.pi / 2))


class Check(Node):
    def __init__(self):
        super().__init__("phase2_check", parameter_overrides=[Parameter("use_sim_time", value=True)])
        self.grid = None
        self.plan = None
        self.trajectory = []
        self.seen = set()
        self.create_subscription(
            OccupancyGrid, "/map", self.on_map,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        self.create_subscription(NavPath, "/plan", self.on_plan, 10)
        self.frames = Buffer()
        self.listener = TransformListener(self.frames, self)
        self.follow = ActionClient(self, FollowWaypoints, "/follow_waypoints")

    def on_map(self, message):
        self.grid = message

    def on_plan(self, message):
        if message.poses:
            self.plan = message

    def on_feedback(self, message):
        waypoint = message.feedback.current_waypoint
        if waypoint not in self.seen:
            self.seen.add(waypoint)
            print(f"Tracking waypoint {waypoint + 1}", flush=True)

    def wait_until(self, condition, seconds, label):
        deadline = time.monotonic() + seconds
        while not condition():
            if time.monotonic() >= deadline:
                raise RuntimeError(f"Timed out waiting for {label}")
            rclpy.spin_once(self, timeout_sec=0.10)

    def record_pose(self):
        if self.frames.can_transform("map", "base_footprint", Time()):
            tf = self.frames.lookup_transform("map", "base_footprint", Time())
            point = tf.transform.translation
            stamp = Time.from_msg(tf.header.stamp).nanoseconds / 1e9
            if not self.trajectory or stamp > self.trajectory[-1][0]:
                self.trajectory.append((stamp, point.x, point.y))

    def wait_for_active(self, name):
        client = self.create_client(GetState, f"/{name}/get_state")
        self.wait_until(client.service_is_ready, 40, f"{name} lifecycle service")
        deadline = time.monotonic() + 35
        while time.monotonic() < deadline:
            response = client.call_async(GetState.Request())
            self.wait_until(response.done, 5, f"{name} lifecycle response")
            if response.result().current_state.id == State.PRIMARY_STATE_ACTIVE:
                return
            rclpy.spin_once(self, timeout_sec=0.20)
        raise RuntimeError(f"{name} did not activate")

    def waypoints_done(self, future):
        self.record_pose()
        return future.done()

    def run(self, output):
        self.wait_until(
            lambda: self.grid is not None and self.follow.server_is_ready()
            and self.frames.can_transform("map", "base_scan", Time()),
            50, "SLAM map, map-to-scan TF and Nav2 action",
        )
        self.wait_for_active("bt_navigator")
        self.wait_for_active("waypoint_follower")
        initial_grid = self.grid
        initial = np.asarray(initial_grid.data)
        if (
            initial_grid.header.frame_id != "map"
            or not math.isclose(initial_grid.info.resolution, 0.10, abs_tol=1e-6)
            or not np.any(initial == 0)
            or not np.any(initial == 100)
        ):
            raise RuntimeError("Expected a 0.10 m SLAM map with free and occupied cells")
        self.record_pose()
        print(f"Initial map {initial_grid.info.width}×{initial_grid.info.height}, "
              f"{np.count_nonzero(initial >= 0)} known cells")

        goal = FollowWaypoints.Goal()
        for x, y, yaw in WAYPOINTS:
            pose = PoseStamped()
            pose.header.frame_id = "map"
            pose.header.stamp = self.get_clock().now().to_msg()
            pose.pose.position.x, pose.pose.position.y = x, y
            pose.pose.orientation.z, pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
            goal.poses.append(pose)
        request = self.follow.send_goal_async(goal, feedback_callback=self.on_feedback)
        self.wait_until(request.done, 10, "waypoint goal response")
        handle = request.result()
        if not handle.accepted:
            raise RuntimeError("Nav2 rejected waypoint goal")

        result_future = handle.get_result_async()
        try:
            self.wait_until(lambda: self.waypoints_done(result_future), 90, "waypoint result")
        except RuntimeError:
            handle.cancel_goal_async()
            rclpy.spin_once(self, timeout_sec=0.25)
            raise
        finally:
            with (output / "trajectory.csv").open("w") as file:
                writer = csv.writer(file)
                writer.writerow(("sim_time_s", "map_x_m", "map_y_m"))
                writer.writerows(self.trajectory)
        result = result_future.result()

        previous_map_time = Time.from_msg(self.grid.header.stamp)
        self.wait_until(lambda: Time.from_msg(self.grid.header.stamp) > previous_map_time, 5, "final SLAM update")
        final = np.asarray(self.grid.data)
        print(f"Final map {self.grid.info.width}×{self.grid.info.height}, "
              f"{np.count_nonzero(final >= 0)} known cells")
        print(f"Action status {result.status}, error {result.result.error_code}, "
              f"missed waypoints {len(result.result.missed_waypoints)}")
        endpoint = self.trajectory[-1][1:]
        error = math.dist(endpoint, WAYPOINTS[-1][:2])
        print(f"Final SLAM pose ({endpoint[0]:.3f}, {endpoint[1]:.3f}) m, target offset {error:.3f} m")
        self.save_image(initial_grid, output / "slam-start.png")
        self.save_image(self.grid, output / "nav2-waypoints.png", show_route=True)
        if (
            result.status != GoalStatus.STATUS_SUCCEEDED or result.result.error_code
            or result.result.missed_waypoints or self.plan is None or error > 0.22
            or np.count_nonzero(final >= 0) <= np.count_nonzero(initial >= 0)
        ):
            raise RuntimeError("Expected two successful waypoints, a valid plan and a growing SLAM map")

    def save_image(self, grid, filename, show_route=False):
        from matplotlib.backends.backend_agg import FigureCanvasAgg
        from matplotlib.colors import ListedColormap
        from matplotlib.figure import Figure

        figure = Figure(figsize=(7.2, 6), layout="constrained")
        FigureCanvasAgg(figure)
        ax = figure.subplots()
        width, height = grid.info.width, grid.info.height
        origin = grid.info.origin.position
        resolution = grid.info.resolution
        cells = np.asarray(grid.data).reshape(height, width)
        colors = np.where(cells < 0, 0, np.where(cells >= 50, 2, 1))
        ax.imshow(
            colors, origin="lower", interpolation="nearest", vmin=0, vmax=2,
            cmap=ListedColormap(["#9ba6b0", "#f2f5f8", "#1d2935"]),
            extent=(origin.x, origin.x + width * resolution, origin.y, origin.y + height * resolution),
        )
        _, xs, ys = zip(*self.trajectory)
        ax.scatter(xs[0], ys[0], s=55, c="#143b6b", label="Start", zorder=4)
        if show_route:
            ax.plot(xs, ys, linewidth=2.3, color="#006cc2", label="SLAM-estimated robot track")
            ax.scatter(xs[-1], ys[-1], s=65, c="#008c69", label="Final pose", zorder=4)
            gx, gy, _ = zip(*WAYPOINTS)
            ax.scatter(gx, gy, marker="x", s=80, linewidths=2.4, c="#c44718",
                       label="Requested waypoints", zorder=5)
            for index, (x, y) in enumerate(zip(gx, gy), 1):
                ax.annotate(str(index), (x, y), xytext=(7, 6), textcoords="offset points", weight="bold")
        ax.set_title("Nav2 waypoint run" if show_route else "SLAM map before motion", loc="left", weight="bold")
        ax.set(xlabel="Map x (m)", ylabel="Map y (m)", aspect="equal")
        ax.legend(loc="upper left", fontsize=8, framealpha=0.95)
        figure.savefig(filename, dpi=155)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    rclpy.init()
    node = Check()
    try:
        node.run(args.output)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
