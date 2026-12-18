"""Run online SLAM and waypoint navigation with the Phase 1 robot."""

from ament_index_python.packages import get_package_share_path
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from multi_robot_bringup.navigation import navigation_actions


def generate_launch_description():
    project = get_package_share_path("multi_robot_bringup")
    slam = get_package_share_path("slam_toolbox")

    return LaunchDescription([
        DeclareLaunchArgument("headless", default_value="true", choices=["true", "false"]),
        DeclareLaunchArgument("rviz", default_value="false", choices=["true", "false"]),
        DeclareLaunchArgument("scan_samples", default_value="72"),
        DeclareLaunchArgument("slam_params_file", default_value=str(project / "config/phase2_slam.yaml")),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(project / "launch/phase1.launch.py")),
            launch_arguments={
                "headless": LaunchConfiguration("headless"),
                "scan_samples": LaunchConfiguration("scan_samples"),
            }.items(),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(slam / "launch/online_async_launch.py")),
            launch_arguments={
                "use_sim_time": "true",
                "slam_params_file": LaunchConfiguration("slam_params_file"),
            }.items(),
        ),
        *navigation_actions(),
        Node(
            package="rviz2",
            executable="rviz2",
            name="rviz2",
            arguments=["-d", str(project / "config/phase2.rviz")],
            parameters=[{"use_sim_time": True}],
            condition=IfCondition(LaunchConfiguration("rviz")),
            output="screen",
        ),
    ])
