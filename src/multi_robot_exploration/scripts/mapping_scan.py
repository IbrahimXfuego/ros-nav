#!/usr/bin/env python3
"""Adapt no-return Gazebo rays for SLAM while keeping the Nav2 scan raw."""

import math

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan


class MappingScan(Node):
    def __init__(self):
        super().__init__("mapping_scan")
        self.output = self.create_publisher(LaserScan, "scan_mapping", qos_profile_sensor_data)
        self.create_subscription(LaserScan, "scan", self.on_scan, qos_profile_sensor_data)

    def on_scan(self, scan):
        # Stay below the sensor maximum and above SLAM's 2.95 m ray-tracing threshold.
        no_return = scan.range_max - 0.01
        scan.ranges = [no_return if reading == math.inf else reading for reading in scan.ranges]
        self.output.publish(scan)


def main():
    rclpy.init()
    node = MappingScan()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
