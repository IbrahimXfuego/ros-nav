#!/usr/bin/env python3
"""Choose exploration goals from live SLAM and delegate execution to Nav2."""

import argparse
import csv
import json
import math
from pathlib import Path
import time

from action_msgs.msg import GoalStatus
from lifecycle_msgs.msg import State
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import NavigateToPose, Spin
from nav_msgs.msg import OccupancyGrid as MapMessage
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener

from multi_robot_exploration import OccupancyGrid, rank_frontiers
from multi_robot_exploration.map_geometry import MapGeometry


def yaw(rotation):
    return math.atan2(2 * (rotation.w * rotation.z + rotation.x * rotation.y),
                      1 - 2 * (rotation.y ** 2 + rotation.z ** 2))


def map_snapshot(message):
    return {
        "width": message.info.width,
        "height": message.info.height,
        "resolution": message.info.resolution,
        "origin": [message.info.origin.position.x, message.info.origin.position.y,
                   yaw(message.info.origin.orientation)],
        "data": list(message.data),
    }


class Explorer(Node):
    def __init__(self, goal_limit, output):
        super().__init__("frontier_explorer", parameter_overrides=[Parameter("use_sim_time", value=True)])
        self.goal_limit = goal_limit
        self.output = output
        self.latest_map = None
        self.map_received_at = 0.0
        self.initial_map = None
        self.goals = []
        self.trajectory = []
        self.pose = None
        self.pose_stamp = None
        self.last_transform_stamp = None
        self.pose_received_at = 0.0
        self.create_subscription(
            MapMessage, "/map", self.on_map,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        self.frames = Buffer()
        self.listener = TransformListener(self.frames, self)
        self.navigator = ActionClient(self, NavigateToPose, "/navigate_to_pose")
        self.spinner = ActionClient(self, Spin, "/spin")
        self.active_goal = None

    def on_map(self, message):
        if (message.header.frame_id == "map" and message.info.width > 0 and message.info.height > 0
                and message.info.resolution > 0
                and len(message.data) == message.info.width * message.info.height):
            self.latest_map = message
            self.map_received_at = time.monotonic()

    def tick(self):
        rclpy.spin_once(self, timeout_sec=0.08)
        if not self.frames.can_transform("map", "base_footprint", Time()):
            return
        transform = self.frames.lookup_transform("map", "base_footprint", Time())
        stamp = Time.from_msg(transform.header.stamp).nanoseconds
        if stamp != self.last_transform_stamp:
            self.last_transform_stamp = stamp
            self.pose_received_at = time.monotonic()
        point = transform.transform.translation
        self.pose = (point.x, point.y, yaw(transform.transform.rotation))
        if not self.trajectory or stamp - self.pose_stamp >= 100_000_000:
            self.trajectory.append((stamp / 1e9, *self.pose))
            self.pose_stamp = stamp

    def wait_until(self, condition, seconds):
        deadline = time.monotonic() + seconds
        while rclpy.ok() and not condition() and time.monotonic() < deadline:
            self.tick()
        return condition()

    def wait_for_active(self, node):
        client = self.create_client(GetState, f"/{node}/get_state")
        if not self.wait_until(client.service_is_ready, 25):
            raise RuntimeError(f"{node} lifecycle service unavailable")
        deadline = time.monotonic() + 25
        while time.monotonic() < deadline:
            future = client.call_async(GetState.Request())
            if not self.wait_until(future.done, 4):
                break
            if future.result().current_state.id == State.PRIMARY_STATE_ACTIVE:
                self.destroy_client(client)
                return
            self.tick()
        raise RuntimeError(f"{node} did not become active")

    def wait_for_map_update(self):
        previous = self.latest_map
        if not self.wait_until(lambda: self.latest_map is not previous, 8):
            raise RuntimeError("SLAM did not publish a fresh map")

    def execute(self, client, goal, timeout):
        request = client.send_goal_async(goal)
        if not self.wait_until(request.done, 10):
            raise RuntimeError("Nav2 did not respond to the goal request")
        handle = request.result()
        if not handle.accepted:
            return "rejected", "", ""
        self.active_goal = handle
        result = handle.get_result_async()
        if not self.wait_until(result.done, timeout):
            cancellation = handle.cancel_goal_async()
            if not self.wait_until(cancellation.done, 5) or not self.wait_until(result.done, 10):
                raise RuntimeError("Nav2 did not confirm goal termination after cancellation")
            self.active_goal = None
            if result.result().status != GoalStatus.STATUS_SUCCEEDED:
                return "timed_out", result.result().result.error_code, result.result().result.error_msg
        self.active_goal = None
        response = result.result()
        success = response.status == GoalStatus.STATUS_SUCCEEDED and response.result.error_code == 0
        return ("succeeded" if success else "failed", response.result.error_code, response.result.error_msg)

    def scan_surroundings(self):
        goal = Spin.Goal()
        goal.target_yaw = math.tau
        goal.time_allowance.sec = 35
        outcome, code, detail = self.execute(self.spinner, goal, 50)
        self.get_logger().info(f"Initial scan rotation: {outcome} {code} {detail}")
        self.wait_for_map_update()

    def choose_frontier(self):
        if time.monotonic() - min(self.map_received_at, self.pose_received_at) > 8:
            raise RuntimeError("No fresh SLAM map and robot pose for planning")
        msg = self.latest_map
        width, height = msg.info.width, msg.info.height
        origin = msg.info.origin
        geometry = MapGeometry(origin.position.x, origin.position.y, yaw(origin.orientation), msg.info.resolution)
        grid = OccupancyGrid([msg.data[y * width:(y + 1) * width] for y in range(height)],
                             msg.info.resolution)
        start = geometry.to_cell(*self.pose[:2])
        previous = [(goal["x"], goal["y"]) for goal in self.goals]
        exclude = set()
        for cell in grid.free_cells():
            centre = geometry.to_map(cell)
            if math.dist(centre, self.pose[:2]) < 0.25 or any(
                math.dist(centre, location) < 0.30 for location in previous
            ):
                exclude.add(cell)
        ranked = rank_frontiers(
            grid, start, clearance_m=0.14, max_standoff_cells=5, excluded_goals=exclude,
        )
        for frontier in ranked:
            # Replan after at most one metre of travel so a changing map can revise the frontier.
            index = min(frontier.cost, max(1, round(1.0 / geometry.resolution)))
            target = frontier.path[index]
            if target in exclude:
                continue
            point = geometry.to_map(target)
            if target == frontier.goal:
                look_at = min((geometry.to_map(cell) for cell in frontier.cells),
                              key=lambda cell: math.dist(point, cell))
            else:
                look_at = geometry.to_map(frontier.path[min(index + 2, frontier.cost)])
            heading = math.atan2(look_at[1] - point[1], look_at[0] - point[0])
            return frontier, point, heading, len(ranked)
        return None

    def run(self):
        self.wait_for_active("bt_navigator")
        self.wait_for_active("behavior_server")
        def ready():
            return (
                self.latest_map is not None and self.pose is not None
                and self.navigator.server_is_ready() and self.spinner.server_is_ready()
            )

        if not self.wait_until(ready, 35):
            raise RuntimeError("SLAM map, robot TF or Nav2 actions unavailable")
        self.initial_map = map_snapshot(self.latest_map)
        self.scan_surroundings()

        for number in range(1, self.goal_limit + 1):
            selection = self.choose_frontier()
            if selection is None:
                self.wait_for_map_update()
                selection = self.choose_frontier()
                if selection is None:
                    return "no_eligible_frontier"
            frontier, (x, y), heading, candidates = selection
            goal = NavigateToPose.Goal()
            goal.pose.header.frame_id = "map"
            goal.pose.header.stamp = self.get_clock().now().to_msg()
            goal.pose.pose.position.x, goal.pose.pose.position.y = x, y
            goal.pose.pose.orientation.z = math.sin(heading / 2)
            goal.pose.pose.orientation.w = math.cos(heading / 2)
            record = {
                "goal": number, "x": x, "y": y, "size": frontier.size,
                "cost_cells": frontier.cost, "score": frontier.score, "candidates": candidates,
                "outcome": "sent", "error_code": "", "detail": "",
            }
            self.goals.append(record)
            self.get_logger().info(
                f"Goal {number}: ({x:.2f}, {y:.2f}), frontier {frontier.size} cells, "
                f"A* cost {frontier.cost} steps"
            )
            outcome, code, detail = self.execute(self.navigator, goal, 50)
            record.update(outcome=outcome, error_code=code, detail=detail)
            self.get_logger().info(f"Goal {number}: {outcome} {code} {detail}")
            self.wait_for_map_update()
        return "goal_limit"

    def save(self, reason):
        final_map = map_snapshot(self.latest_map) if self.latest_map else None
        maps = {"initial": self.initial_map, "final": final_map}
        known = {
            name: sum(value >= 0 for value in snapshot["data"]) if snapshot else 0
            for name, snapshot in maps.items()
        }
        succeeded = sum(goal["outcome"] == "succeeded" for goal in self.goals)
        summary = {
            "stop_reason": reason,
            "goals_attempted": len(self.goals),
            "goals_succeeded": succeeded,
            "initial_known_cells": known["initial"],
            "final_known_cells": known["final"],
        }
        (self.output / "summary.json").write_text(json.dumps(summary, indent=2) + "\n")
        (self.output / "maps.json").write_text(json.dumps(maps) + "\n")
        with (self.output / "trajectory.csv").open("w") as stream:
            writer = csv.writer(stream)
            writer.writerow(("sim_time_s", "x", "y", "yaw"))
            writer.writerows(self.trajectory)
        if self.goals:
            with (self.output / "goals.csv").open("w") as stream:
                writer = csv.DictWriter(stream, fieldnames=list(self.goals[0]))
                writer.writeheader()
                writer.writerows(self.goals)
        print(json.dumps(summary), flush=True)
        return succeeded > 0 and known["final"] > known["initial"]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument("--max-goals", type=int, default=8)
    options = parser.parse_args()
    if options.max_goals < 1:
        parser.error("--max-goals must be positive")
    options.output.mkdir(parents=True, exist_ok=True)
    rclpy.init()
    node = Explorer(options.max_goals, options.output)
    reason = "error"
    try:
        reason = node.run()
    finally:
        if node.active_goal and rclpy.ok():
            cancellation = node.active_goal.cancel_goal_async()
            node.wait_until(cancellation.done, 5)
        passed = node.save(reason)
        node.destroy_node()
        rclpy.try_shutdown()
    if not passed:
        raise SystemExit("Expected a successful frontier goal and SLAM map growth")


if __name__ == "__main__":
    main()
