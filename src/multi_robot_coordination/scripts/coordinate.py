#!/usr/bin/env python3
"""Fuse two live SLAM maps and dispatch distinct frontier legs."""

import csv
from dataclasses import dataclass
from functools import partial
import json
import math
from pathlib import Path
import time

from action_msgs.msg import GoalStatus
from builtin_interfaces.msg import Time as TimeMessage
from lifecycle_msgs.msg import State
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import NavigateToPose, Spin
from nav2_msgs.srv import ManageLifecycleNodes
from nav_msgs.msg import OccupancyGrid as MapMessage
import rclpy
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener

from multi_robot_coordination.allocation import Candidate, allocate
from multi_robot_coordination.fusion import AlignedMap, align_geometry, fuse_maps
from multi_robot_coordination.planning import candidates_for
from multi_robot_exploration import OccupancyGrid
from multi_robot_exploration.map_geometry import MapGeometry


@dataclass
class ActiveGoal:
    candidate: Candidate
    request: object
    deadline: float
    handle: object = None
    result: object = None
    cancellation: object = None
    cancel_reason: str = ""
    sim_deadline: float | None = None


class Coordinator(Node):
    def __init__(self):
        super().__init__("team_coordinator")
        names = self.declare_parameter("robots", ["robot1", "robot2"]).value
        xs = self.declare_parameter("spawn_x", [-3.0, 1.0]).value
        ys = self.declare_parameter("spawn_y", [-2.0, 2.6]).value
        angles = self.declare_parameter("spawn_yaw", [0.0, 0.0]).value
        goal_budget = self.declare_parameter("goals_per_robot", 3).value
        self.mode = self.declare_parameter("mode", "coordinated").value
        self.duration = self.declare_parameter("duration_sim_s", 0.0).value
        output = self.declare_parameter("output_dir", "").value
        expected = 1 if self.mode == "single" else 2
        if len(names) != expected or len(set(names)) != len(names) or goal_budget < 1:
            raise ValueError("Configure distinct robots and a positive per-robot goal budget")
        self.spawns = dict(zip(names, zip(xs, ys, angles, strict=True), strict=True))
        self.goal_budget = goal_budget
        self.output = Path(output) if output else None
        self.maps = {}
        self.map_times = {}
        self.scans = {}
        self.clock_first = self.clock_last = None
        self.active = {}
        self.events = []
        self.recent = {name: [] for name in names}
        self.attempts = dict.fromkeys(names, 0)
        self.completed = dict.fromkeys(names, 0)
        self.trajectories = {name: [] for name in names}
        self.concurrent_batches = 0
        self.initial = self.latest = None
        self.aligned = {}
        self.completion_sim_s = None
        self.buffer = Buffer()
        map_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.publisher = self.create_publisher(MapMessage, "/shared_map", map_qos)
        if self.duration:
            self.window_start = self.create_publisher(TimeMessage, "/evaluation/start", map_qos)
            self.window_stop = self.create_publisher(TimeMessage, "/evaluation/stop", map_qos)
        self.create_subscription(Clock, "/clock", self.on_clock, qos_profile_sensor_data)
        self.listeners = []
        self.nav = {}
        self.spin_clients = {}
        for name in names:
            self.create_subscription(MapMessage, f"/{name}/map", partial(self.on_map, name), map_qos)
            self.create_subscription(
                LaserScan, f"/{name}/scan", partial(self.on_scan, name), qos_profile_sensor_data,
            )
            self.listeners.append(TransformListener(
                self.buffer, self, tf_topic=f"/{name}/tf", tf_static_topic=f"/{name}/tf_static",
            ))
            self.nav[name] = ActionClient(self, NavigateToPose, f"/{name}/navigate_to_pose")
            self.spin_clients[name] = ActionClient(self, Spin, f"/{name}/spin")

    def on_clock(self, msg):
        self.clock_last = Time.from_msg(msg.clock).nanoseconds
        if self.clock_first is None:
            self.clock_first = self.clock_last

    def on_scan(self, name, scan):
        if scan.header.frame_id == f"{name}/base_scan":
            self.scans[name] = len(scan.ranges)

    def on_map(self, name, msg):
        width, height = msg.info.width, msg.info.height
        if (msg.header.frame_id != f"{name}/map" or min(width, height) < 1
                or width * height != len(msg.data) or msg.info.resolution <= 0):
            return
        origin = msg.info.origin
        q = origin.orientation
        angle = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2))
        self.maps[name] = AlignedMap(
            OccupancyGrid(
                [msg.data[y * width:(y + 1) * width] for y in range(height)], msg.info.resolution,
            ),
            MapGeometry(origin.position.x, origin.position.y, angle, msg.info.resolution),
        )
        self.map_times[name] = time.monotonic()

    def wait_for(self, condition, duration, label):
        deadline = time.monotonic() + duration
        while not condition() and time.monotonic() < deadline and rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.08)
        if not condition():
            raise RuntimeError(f"Timed out waiting for {label}")

    def pose(self, name):
        if not self.buffer.can_transform(f"{name}/map", f"{name}/base_footprint", Time()):
            return None
        transform = self.buffer.lookup_transform(f"{name}/map", f"{name}/base_footprint", Time())
        point = transform.transform.translation
        x, y, yaw = self.spawns[name]
        c, s = math.cos(yaw), math.sin(yaw)
        return x + c * point.x - s * point.y, y + s * point.x + c * point.y

    def ready(self):
        return (
            self.clock_first is not None and self.clock_last > self.clock_first
            and set(self.maps) == set(self.spawns) and set(self.scans) == set(self.spawns)
            and all(self.pose(name) is not None for name in self.spawns)
            and all(self.nav[name].server_is_ready() and self.spin_clients[name].server_is_ready()
                    for name in self.spawns)
        )

    def wait_for_navigation(self):
        services = {
            name: self.create_client(GetState, f"/{name}/bt_navigator/get_state")
            for name in self.spawns
        }
        self.wait_for(lambda: all(client.service_is_ready() for client in services.values()), 35,
                      "both navigator lifecycle services")
        deadline = time.monotonic() + 45
        while time.monotonic() < deadline:
            futures = [client.call_async(GetState.Request()) for client in services.values()]
            self.wait_for(lambda: all(future.done() for future in futures), 8, "navigator lifecycle replies")
            if all(future.result().current_state.id == State.PRIMARY_STATE_ACTIVE for future in futures):
                return
            rclpy.spin_once(self, timeout_sec=0.25)
        raise RuntimeError("Both navigators must activate")

    def initial_scans(self):
        requests = {}
        for name, client in self.spin_clients.items():
            goal = Spin.Goal()
            goal.target_yaw = math.tau
            goal.time_allowance.sec = 35
            requests[name] = client.send_goal_async(goal)
        self.wait_for(lambda: all(future.done() for future in requests.values()), 15, "scan rotation acceptance")
        handles = {name: future.result() for name, future in requests.items()}
        results = {name: handle.get_result_async() for name, handle in handles.items() if handle.accepted}
        try:
            self.wait_for(lambda: all(future.done() for future in results.values()), 50, "scan rotations")
        except RuntimeError:
            for name, future in results.items():
                if not future.done():
                    handles[name].cancel_goal_async()
            raise
        for name in handles:
            status = results[name].result().status if name in results else "rejected"
            self.get_logger().info(f"{name} initial rotation result {status}")

    def publish_map(self):
        self.aligned = {
            name: AlignedMap(item.grid, align_geometry(item.geometry, self.spawns[name]))
            for name, item in self.maps.items()
        }
        self.latest = fuse_maps(list(self.aligned.values()))
        if self.initial is None:
            self.initial = self.latest
        msg = MapMessage()
        msg.header.frame_id = "shared_map"
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.info.width, msg.info.height = self.latest.grid.width, self.latest.grid.height
        msg.info.resolution = self.latest.grid.resolution
        msg.info.origin.position.x, msg.info.origin.position.y = self.latest.geometry.x, self.latest.geometry.y
        msg.info.origin.orientation.w = 1.0
        msg.data = [value for row in self.latest.grid.rows for value in row]
        self.publisher.publish(msg)

    def dispatch(self, candidates):
        if len(candidates) > 1:
            self.concurrent_batches += 1
        for candidate in candidates:
            name = candidate.robot
            target = NavigateToPose.Goal()
            target.pose.header.frame_id = f"{name}/map"
            target.pose.header.stamp = self.get_clock().now().to_msg()
            target.pose.pose.position.x, target.pose.pose.position.y = candidate.local_goal
            target.pose.pose.orientation.z = math.sin(candidate.yaw / 2)
            target.pose.pose.orientation.w = math.cos(candidate.yaw / 2)
            request = self.nav[name].send_goal_async(target)
            self.active[name] = ActiveGoal(candidate, request, time.monotonic() + 15)
            self.attempts[name] += 1
            self.event(candidate, "assigned")

    def event(self, candidate, state):
        row = [self.get_clock().now().nanoseconds / 1e9, candidate.robot, state,
               *candidate.region, *candidate.goal, candidate.cost, candidate.size]
        self.events.append(row)
        self.get_logger().info(
            f"{candidate.robot}: {state} goal ({candidate.goal[0]:.2f}, {candidate.goal[1]:.2f}) "
            f"for region ({candidate.region[0]:.2f}, {candidate.region[1]:.2f})"
        )

    def release(self, name, event):
        candidate = self.active.pop(name).candidate
        self.recent[name].append((candidate.goal, time.monotonic() + (20 if event == "succeeded" else 45)))
        if event == "succeeded":
            self.completed[name] += 1
        self.event(candidate, event)

    def update_actions(self):
        now = time.monotonic()
        sim_time = self.get_clock().now().nanoseconds / 1e9
        for name, active in list(self.active.items()):
            if active.handle is None:
                if not active.request.done():
                    if now > active.deadline:
                        raise RuntimeError(f"{name} did not acknowledge its goal")
                    continue
                active.handle = active.request.result()
                if not active.handle.accepted:
                    self.release(name, "rejected")
                    continue
                active.result = active.handle.get_result_async()
                active.deadline = now + (90 if self.duration else 45)
                if self.duration:
                    active.sim_deadline = sim_time + 35
            if active.result.done():
                outcome = active.result.result()
                success = outcome.status == GoalStatus.STATUS_SUCCEEDED and outcome.result.error_code == 0
                self.release(name, "succeeded" if success else active.cancel_reason or "failed")
                continue
            if active.cancellation is not None:
                if now > active.deadline:
                    raise RuntimeError(f"{name} did not finish after cancellation")
                continue
            # Keep a reservation until Nav2 confirms a terminal result.
            if self.latest is None:
                continue
            target_map = self.latest if self.mode == "coordinated" else self.aligned[name]
            target = target_map.geometry.to_cell(*active.candidate.goal)
            blocked = target_map.grid.contains(target) and target_map.grid.occupancy(target) > 0
            if now > active.deadline or (
                active.sim_deadline is not None and sim_time >= active.sim_deadline
            ) or blocked:
                active.cancel_reason = "invalidated" if blocked else "timed_out"
                active.cancellation = active.handle.cancel_goal_async()
                active.deadline = now + 12
                self.event(active.candidate, f"cancelling_{active.cancel_reason}")

    def run(self):
        self.wait_for(self.ready, 80, "distinct scans, SLAM maps, robot poses and clock")
        self.wait_for_navigation()
        self.publish_map()
        self.initial_scans()
        started = self.get_clock().now()
        if self.duration:
            self.window_start.publish(started.to_msg())
        next_plan = time.monotonic()
        last_empty_maps = None
        empty = 0
        deadline = time.monotonic() + 300
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.08)
            self.update_actions()
            now = time.monotonic()
            if now < next_plan:
                continue
            next_plan = now + 1.0
            if any(now - stamp > 10 for stamp in self.map_times.values()):
                raise RuntimeError("One of the robot maps is stale")
            self.publish_map()
            poses = {name: self.pose(name) for name in self.spawns}
            now_sim = self.get_clock().now().nanoseconds / 1e9
            for name, pose in poses.items():
                if pose is not None:
                    self.trajectories[name].append((now_sim, *pose))
            elapsed = now_sim - started.nanoseconds / 1e9
            if self.duration and elapsed >= self.duration:
                self.window_stop.publish(self.get_clock().now().to_msg())
                return "fixed_sim_time"
            if not self.active and all(count >= self.goal_budget for count in self.attempts.values()):
                if self.duration:
                    continue
                return "goal_budget"
            candidates = []
            for name, point in poses.items():
                if point is None or name in self.active or self.attempts[name] >= self.goal_budget:
                    continue
                self.recent[name] = [(xy, expiry) for xy, expiry in self.recent[name] if expiry > now]
                candidates.extend(candidates_for(
                    name, self.latest if self.mode == "coordinated" else self.aligned[name],
                    self.maps[name], self.spawns[name], point,
                    [xy for xy, _ in self.recent[name]],
                ))
            if self.mode == "coordinated":
                picked = allocate(candidates, (active.candidate for active in self.active.values()))
            else:
                picked = tuple(candidate for name in self.spawns for candidate in allocate(
                    (item for item in candidates if item.robot == name),
                ))
            self.dispatch(picked)
            if self.active:
                empty = 0
                self.completion_sim_s = None
            else:
                signature = tuple(self.map_times.values())
                if signature != last_empty_maps:
                    empty += 1
                    last_empty_maps = signature
                if empty >= 3:
                    if self.duration:
                        if self.completion_sim_s is None:
                            self.completion_sim_s = elapsed
                    else:
                        return "no_eligible_frontier"
        return "run_deadline"

    def stop_active(self):
        for active in self.active.values():
            if active.handle is not None and active.handle.accepted:
                active.handle.cancel_goal_async()
        if self.active and rclpy.ok():
            deadline = time.monotonic() + 3
            while rclpy.ok() and time.monotonic() < deadline:
                rclpy.spin_once(self, timeout_sec=0.1)

    def shutdown_navigation(self):
        clients = {
            name: self.create_client(
                ManageLifecycleNodes, f"/{name}/lifecycle_manager_navigation/manage_nodes",
            ) for name in self.spawns
        }
        try:
            self.wait_for(lambda: all(client.service_is_ready() for client in clients.values()),
                          4, "Nav2 shutdown services")
            request = ManageLifecycleNodes.Request(command=ManageLifecycleNodes.Request.SHUTDOWN)
            replies = {name: client.call_async(request) for name, client in clients.items()}
            self.wait_for(lambda: all(reply.done() for reply in replies.values()), 25, "Nav2 shutdown")
            failed = [name for name, reply in replies.items() if not reply.result().success]
            if failed:
                raise RuntimeError(f"Nav2 shutdown failed for {', '.join(failed)}")
        finally:
            for client in clients.values():
                self.destroy_client(client)

    def save(self, reason):
        def snapshot(map_data):
            if map_data is None:
                return None
            return {
                "x": map_data.geometry.x, "y": map_data.geometry.y,
                "resolution": map_data.grid.resolution, "rows": map_data.grid.rows,
            }

        initial, final = snapshot(self.initial), snapshot(self.latest)
        summary = {
            "stop_reason": reason, "scans": self.scans, "attempts": self.attempts,
            "mode": self.mode, "completion_sim_s": self.completion_sim_s,
            "completed": self.completed, "concurrent_batches": self.concurrent_batches,
            "initial_known_cells": sum(value >= 0 for row in initial["rows"] for value in row) if initial else 0,
            "final_known_cells": sum(value >= 0 for row in final["rows"] for value in row) if final else 0,
            "clock_advanced": self.clock_first is not None and self.clock_last > self.clock_first,
            "map_frames": sorted(f"{name}/map" for name in self.maps),
        }
        print(json.dumps(summary), flush=True)
        if self.output:
            self.output.mkdir(parents=True, exist_ok=True)
            (self.output / "summary.json").write_text(json.dumps(summary, indent=2) + "\n")
            (self.output / "shared_maps.json").write_text(json.dumps({"initial": initial, "final": final}) + "\n")
            (self.output / "trajectories.json").write_text(json.dumps(self.trajectories) + "\n")
            with (self.output / "assignments.csv").open("w") as stream:
                writer = csv.writer(stream)
                writer.writerow(("sim_seconds", "robot", "event", "region_x", "region_y",
                                 "goal_x", "goal_y", "cost_cells", "cluster_size"))
                writer.writerows(self.events)


def main():
    rclpy.init()
    node = Coordinator()
    reason = "error"
    try:
        reason = node.run()
    except (KeyboardInterrupt, ExternalShutdownException):
        reason = "interrupted"
    finally:
        node.stop_active()
        node.save(reason)
        if reason in {"goal_budget", "no_eligible_frontier", "fixed_sim_time"} and rclpy.ok():
            try:
                node.shutdown_navigation()
            except RuntimeError as error:
                node.get_logger().warning(str(error))
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
