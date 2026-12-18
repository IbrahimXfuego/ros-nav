"""Bring up one TurtleBot3 Burger in the Phase 1 office."""

import math

from ament_index_python.packages import get_package_share_path
from launch import LaunchDescription
from launch.actions import (
    AppendEnvironmentVariable,
    DeclareLaunchArgument,
    ExecuteProcess,
    OpaqueFunction,
    RegisterEventHandler,
    Shutdown,
)
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from multi_robot_bringup.burger import burger_sdf, stop_if_spawn_failed


def start_simulation(context):
    project = get_package_share_path("multi_robot_bringup")
    upstream = get_package_share_path("turtlebot3_gazebo")
    world = project / "worlds/phase1_office.sdf"

    samples = int(LaunchConfiguration("scan_samples").perform(context))
    max_range = float(LaunchConfiguration("scan_range").perform(context))
    if samples < 2:
        raise ValueError("scan_samples must be an integer of at least 2")
    if not math.isfinite(max_range) or max_range <= 0.12:
        raise ValueError("scan_range must be finite and above the Burger's 0.12 m minimum")

    model = burger_sdf(upstream / "models/turtlebot3_burger/model.sdf", samples, max_range)
    robot_description = (upstream / "urdf/turtlebot3_burger.urdf").read_text()
    gz_args = ["gz", "sim", "--force-version", "10", "-r"]
    if LaunchConfiguration("headless").perform(context) == "true":
        gz_args.extend(["-s", "--headless-rendering"])

    gazebo = ExecuteProcess(
        cmd=[*gz_args, str(world)],
        output="screen",
        on_exit=Shutdown(reason="Gazebo exited"),
    )
    spawn = Node(
        package="ros_gz_sim",
        executable="create",
        arguments=[
            "-world", "phase1_office", "-name", "burger", "-string", model,
            "-x", "-3.0", "-y", "-2.0", "-z", "0.01",
        ],
        output="screen",
    )
    return [
        AppendEnvironmentVariable("GZ_SIM_RESOURCE_PATH", str(upstream / "models")),
        RegisterEventHandler(OnProcessExit(target_action=spawn, on_exit=stop_if_spawn_failed)),
        gazebo,
        spawn,
        Node(
            package="ros_gz_bridge",
            executable="parameter_bridge",
            parameters=[{"config_file": str(project / "config/phase1_bridge.yaml")}],
            output="screen",
        ),
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            parameters=[{"robot_description": robot_description, "use_sim_time": True}],
            output="screen",
        ),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            "headless", default_value="true", choices=["true", "false"],
            description="Run a server with EGL sensor rendering and no Gazebo GUI",
        ),
        DeclareLaunchArgument(
            "scan_samples", default_value="72", description="Horizontal LiDAR samples per scan",
        ),
        DeclareLaunchArgument(
            "scan_range", default_value="3.0", description="Maximum LiDAR range in metres",
        ),
        OpaqueFunction(function=start_simulation),
    ])
