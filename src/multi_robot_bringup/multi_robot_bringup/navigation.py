"""Common Nav2 settings and lifecycle management for the office demo."""

from ament_index_python.packages import get_package_share_path
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from launch_ros.descriptions import ParameterFile
from nav2_common.launch import RewrittenYaml


def navigation_parameters(nav2, overrides):
    return RewrittenYaml(
        source_file=str(nav2 / "params/nav2_params.yaml"),
        param_rewrites={
            "planner_server.ros__parameters.GridBased.use_astar": "true",
            "planner_server.ros__parameters.GridBased.allow_unknown": "false",
            "controller_server.ros__parameters.FollowPath.batch_size": "500",
            "controller_server.ros__parameters.FollowPath.visualize": "false",
            "controller_server.ros__parameters.FollowPath.vx_max": "0.22",
            "controller_server.ros__parameters.general_goal_checker.xy_goal_tolerance": "0.15",
            "controller_server.ros__parameters.progress_checker.required_movement_radius": "0.15",
            "waypoint_follower.ros__parameters.stop_on_failure": "true",
            "robot_radius": "0.14",
            "inflation_radius": "0.35",
            "controller_server.ros__parameters.enable_stamped_cmd_vel": "true",
            "behavior_server.ros__parameters.enable_stamped_cmd_vel": "true",
            "velocity_smoother.ros__parameters.enable_stamped_cmd_vel": "true",
            "collision_monitor.ros__parameters.enable_stamped_cmd_vel": "true",
            **(overrides or {}),
        },
        convert_types=True,
    )


def navigation_actions(namespace="", overrides=None, composed=False):
    nav2 = get_package_share_path("nav2_bringup")
    nav_params = navigation_parameters(nav2, overrides)
    container = [Node(
        package="rclcpp_components", executable="component_container",
        namespace=namespace, name="nav2_container", output="screen",
        arguments=["--isolated", "--executor-type", "single-threaded"],
        remappings=[("/tf", "tf"), ("/tf_static", "tf_static")],
        # Costmaps created inside controller/planner components read the container's ROS arguments.
        parameters=[ParameterFile(RewrittenYaml(
            source_file=nav_params,
            root_key=namespace,
            param_rewrites={},
            value_rewrites={"KEEPOUT_ZONE_ENABLED": "false", "SPEED_ZONE_ENABLED": "false"},
            convert_types=True,
        ), allow_substs=True), {"use_sim_time": True}],
    )] if composed else []
    return [
        *container,
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(nav2 / "launch/navigation_launch.py")),
            launch_arguments={
                "namespace": namespace,
                "use_composition": str(composed),
                "use_sim_time": "true",
                "params_file": nav_params,
                "use_keepout_zones": "false",
                "use_speed_zones": "false",
            }.items(),
        ),
        Node(
            package="nav2_lifecycle_manager",
            executable="lifecycle_manager",
            name="lifecycle_manager_navigation",
            namespace=namespace,
            parameters=[{
                "use_sim_time": True,
                "autostart": True,
                "node_names": [
                    "controller_server", "smoother_server", "planner_server", "route_server",
                    "behavior_server", "velocity_smoother", "collision_monitor", "bt_navigator",
                    "waypoint_follower", "docking_server", "following_server",
                ],
            }],
            output="screen",
        ),
    ]
