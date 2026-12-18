#!/usr/bin/env python3
"""Drive and check a running Phase 1 office through ROS interfaces."""

import argparse
import math
import time

from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener


def require(condition, message):
    if not condition:
        raise RuntimeError(message)


def yaw(odom):
    q = odom.pose.pose.orientation
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2))


def distance(a, b):
    p, q = a.pose.pose.position, b.pose.pose.position
    return math.hypot(p.x - q.x, p.y - q.y)


class OfficeCheck(Node):
    def __init__(self):
        super().__init__("phase1_check", parameter_overrides=[Parameter("use_sim_time", value=True)])
        self.scan = self.odom = None
        self.first_clock = self.last_clock = None
        self.create_subscription(Clock, "/clock", self.on_clock, qos_profile_sensor_data)
        self.create_subscription(LaserScan, "/scan", self.on_scan, qos_profile_sensor_data)
        self.create_subscription(Odometry, "/odom", self.on_odom, qos_profile_sensor_data)
        self.commands = self.create_publisher(TwistStamped, "/cmd_vel", 10)
        self.transforms = Buffer()
        self.listener = TransformListener(self.transforms, self)

    def on_clock(self, msg):
        self.last_clock = Time.from_msg(msg.clock).nanoseconds
        if self.first_clock is None:
            self.first_clock = self.last_clock

    def on_scan(self, msg):
        self.scan = msg

    def on_odom(self, msg):
        self.odom = msg

    def wait_for_interfaces(self):
        deadline = time.monotonic() + 30
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
            if (
                self.scan is not None
                and self.odom is not None
                and self.first_clock is not None
                and self.last_clock > self.first_clock
                and self.commands.get_subscription_count() > 0
                and self.transforms.can_transform("odom", "base_scan", Time.from_msg(self.scan.header.stamp))
                and self.transforms.can_transform("base_link", "wheel_left_link", Time())
                and self.transforms.can_transform("base_link", "wheel_right_link", Time())
            ):
                return
        raise RuntimeError(
            f"Timed out waiting for interfaces (clock={self.first_clock, self.last_clock}, "
            f"scan={self.scan is not None}, odom={self.odom is not None}, "
            f"command subscribers={self.commands.get_subscription_count()}, "
            f"TF frames={self.transforms.all_frames_as_yaml()})"
        )

    def publish(self, linear, angular):
        message = TwistStamped()
        message.header.stamp = self.get_clock().now().to_msg()
        message.twist.linear.x = linear
        message.twist.angular.z = angular
        self.commands.publish(message)

    def drive(self, seconds, linear=0.0, angular=0.0):
        target = self.last_clock + int(seconds * 1e9)
        deadline = time.monotonic() + 15
        while self.last_clock < target:
            require(time.monotonic() < deadline, "Simulation clock stalled during drive")
            self.publish(linear, angular)
            until = time.monotonic() + 0.05
            while (remaining := until - time.monotonic()) > 0:
                rclpy.spin_once(self, timeout_sec=remaining)
        return self.odom

    def check(self, samples, max_range):
        self.wait_for_interfaces()
        scan = self.scan
        require(self.odom.header.frame_id == "odom", "Unexpected odometry frame")
        require(self.odom.child_frame_id == "base_footprint", "Unexpected odometry child frame")
        require(scan.header.frame_id == "base_scan", "Unexpected laser frame")
        require(len(scan.ranges) == samples, f"Expected {samples} rays, got {len(scan.ranges)}")
        require(math.isclose(scan.range_max, max_range, abs_tol=1e-5), "Unexpected laser range")
        require(math.isclose(samples * scan.angle_increment, math.tau, abs_tol=1e-4),
                "Laser rays do not span a full circle")
        require(Time.from_msg(self.odom.header.stamp).nanoseconds > 0, "Missing odometry timestamp")
        require(Time.from_msg(scan.header.stamp).nanoseconds > 0, "Missing scan timestamp")
        finite = [value for value in scan.ranges if math.isfinite(value)]
        require(finite, "No finite laser returns from the office")
        print(f"Clock {self.first_clock / 1e9:.3f} → {self.last_clock / 1e9:.3f} s")
        print(f"Scan {len(scan.ranges)} rays, {len(finite)} finite, max {scan.range_max:.2f} m, "
              f"increment {math.degrees(scan.angle_increment):.2f}°")
        print("TF odom → base_footprint → base_link → base_scan at scan time; both wheel frames present")

        start = self.drive(0.5)
        forward = self.drive(2.0, linear=0.15)
        settled = self.drive(0.5)
        turned = self.drive(1.5, angular=0.4)
        stopped = self.drive(0.5)
        held = self.drive(0.5)
        dx = forward.pose.pose.position.x - start.pose.pose.position.x
        yaw_delta = math.remainder(yaw(turned) - yaw(settled), math.tau)
        drift = distance(stopped, held)
        require(dx > 0.15, f"Forward command produced only {dx:.3f} m in +x")
        require(yaw_delta > 0.30, f"Turn command produced only {yaw_delta:.3f} rad")
        require(drift < 0.02 and abs(held.twist.twist.angular.z) < 0.05,
                "Robot did not settle after zero command")
        print(f"Forward Δx {dx:.3f} m, turn Δyaw {yaw_delta:.3f} rad, stopped drift {drift:.4f} m")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scan-samples", type=int, default=72)
    parser.add_argument("--scan-range", type=float, default=3.0)
    args = parser.parse_args()

    rclpy.init()
    node = OfficeCheck()
    try:
        node.check(args.scan_samples, args.scan_range)
    finally:
        if rclpy.ok():
            node.publish(0.0, 0.0)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
