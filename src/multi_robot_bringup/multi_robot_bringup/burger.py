"""Reusable Gazebo Burger asset configuration."""

import math
import xml.etree.ElementTree as ET

from launch.actions import Shutdown


def burger_sdf(model_path, samples, max_range, namespace=''):
    """Configure the installed model's horizontal LiDAR without modifying the underlay."""
    model = ET.parse(model_path)
    lidar = model.find(".//sensor[@type='gpu_lidar']/lidar")
    if lidar is None:
        raise ValueError(f"No GPU LiDAR in {model_path}")

    lidar.find("scan/horizontal/samples").text = str(samples)
    lidar.find("scan/horizontal/min_angle").text = str(-math.pi)
    lidar.find("scan/horizontal/max_angle").text = str(math.pi - math.tau / samples)
    lidar.find("range/max").text = str(max_range)
    if namespace:
        sensor = model.find(".//sensor[@type='gpu_lidar']")
        sensor.find("topic").text = f"/{namespace}/scan"
        sensor.find("gz_frame_id").text = f"{namespace}/base_scan"
        diff_drive = model.find(".//plugin[@name='gz::sim::systems::DiffDrive']")
        for tag, name in (("topic", "cmd_vel"), ("odom_topic", "odom"), ("tf_topic", "tf")):
            diff_drive.find(tag).text = f"/{namespace}/{name}"
        diff_drive.find("frame_id").text = f"{namespace}/odom"
        diff_drive.find("child_frame_id").text = f"{namespace}/base_footprint"
        joint_state = model.find(".//plugin[@name='gz::sim::systems::JointStatePublisher']")
        joint_state.find("topic").text = f"/{namespace}/joint_states"
        imu = model.find(".//sensor[@type='imu']/topic")
        if imu is not None:
            imu.text = f"/{namespace}/imu"
    return ET.tostring(model.getroot(), encoding="unicode")


def stop_if_spawn_failed(event, _context):
    if event.returncode != 0:
        return [Shutdown(reason=f"Burger spawner exited with code {event.returncode}")]
    return []


