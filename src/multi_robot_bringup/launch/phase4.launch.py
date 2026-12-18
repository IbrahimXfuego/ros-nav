"""Start the single-robot exploration stack and enable mapping during rotation."""

from ament_index_python.packages import get_package_share_path
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from nav2_common.launch import RewrittenYaml


def generate_launch_description():
    project = get_package_share_path("multi_robot_bringup")
    slam = RewrittenYaml(
        source_file=str(project / "config/phase2_slam.yaml"),
        param_rewrites={
            "minimum_travel_distance": "0.0",
            "max_laser_range": "2.95",
            "scan_topic": "/scan_mapping",
            "slam_toolbox.ros__parameters.check_min_dist_and_heading_precisely": "true",
        },
        convert_types=True,
    )
    return LaunchDescription([
        DeclareLaunchArgument("headless", default_value="true", choices=["true", "false"]),
        DeclareLaunchArgument("rviz", default_value="false", choices=["true", "false"]),
        DeclareLaunchArgument("scan_samples", default_value="360"),
        Node(package="multi_robot_exploration", executable="mapping_scan", output="screen"),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(project / "launch/phase2.launch.py")),
            launch_arguments={
                "headless": LaunchConfiguration("headless"),
                "rviz": LaunchConfiguration("rviz"),
                "scan_samples": LaunchConfiguration("scan_samples"),
                "slam_params_file": slam,
            }.items(),
        ),
    ])
