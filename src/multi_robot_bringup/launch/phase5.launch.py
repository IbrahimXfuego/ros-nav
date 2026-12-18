"""Launch two independent robot stacks in one Gazebo office."""

import math
from pathlib import Path

from ament_index_python.packages import get_package_share_path
from launch import LaunchDescription
from launch.actions import (
    AppendEnvironmentVariable, DeclareLaunchArgument, EmitEvent, ExecuteProcess, GroupAction,
    OpaqueFunction, RegisterEventHandler, Shutdown,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.events import matches_action
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import LifecycleNode, Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.event_handlers import OnStateTransition
from launch_ros.events.lifecycle import ChangeState
from lifecycle_msgs.msg import Transition
import yaml

from multi_robot_bringup.burger import burger_sdf, stop_if_spawn_failed
from multi_robot_bringup.evaluation import decorate_model, evaluation_bridges, instrument_world
from multi_robot_bringup.navigation import navigation_actions


def bridge(name, topics):
    params = {"bridge_names": list(topics)}
    for channel, description in topics.items():
        params.update({f"bridges.{channel}.{key}": value for key, value in description.items()})
    return Node(
        package="ros_gz_bridge", executable="parameter_bridge", name=name,
        parameters=[params], output="screen",
    )


def shutdown_once(reason):
    def on_exit(_event, context):
        return [] if context.is_shutdown else [Shutdown(reason=reason)]

    return on_exit


def robot_actions(name, pose, upstream, samples, scan_range, bridge_config, evaluate, marker):
    model = burger_sdf(upstream / "models/turtlebot3_burger/model.sdf", samples, scan_range, name)
    if evaluate or marker:
        model = decorate_model(model, name, evaluate, marker)
    robot_description = (upstream / "urdf/turtlebot3_burger.urdf").read_text()
    x, y, yaw = map(str, pose)
    remaps = [("/tf", "tf"), ("/tf_static", "tf_static")]
    spawn = Node(
        package="ros_gz_sim", executable="create", namespace=name, output="screen",
        arguments=[
            "-world", "phase1_office", "-name", name, "-string", model,
            "-x", x, "-y", y, "-z", "0.01", "-Y", yaw,
        ],
    )
    slam = LifecycleNode(
        package="slam_toolbox", executable="async_slam_toolbox_node",
        name="slam_toolbox", namespace=name, output="screen",
        remappings=remaps + [("/map", "map"), ("/map_metadata", "map_metadata")],
        parameters=[{
            "use_sim_time": True, "mode": "mapping", "map_frame": f"{name}/map",
            "map_name": f"/{name}/map", "solver_plugin": "solver_plugins::CeresSolver",
            "odom_frame": f"{name}/odom", "base_frame": f"{name}/base_footprint",
            "scan_topic": f"/{name}/scan_mapping", "resolution": 0.10,
            "min_laser_range": 0.12, "max_laser_range": scan_range - 0.05,
            "minimum_travel_distance": 0.0, "minimum_travel_heading": 0.20,
            "check_min_dist_and_heading_precisely": True, "minimum_time_interval": 0.20,
            "map_update_interval": 1.0, "transform_publish_period": 0.05,
            "min_pass_through": 1,
        }],
    )
    nav_frames = {
        "robot_base_frame": f"{name}/base_link",
        "base_frame": f"{name}/base_link",
        "base_frame_id": f"{name}/base_footprint",
        "odom_frame_id": f"{name}/odom",
        "map_frame_id": f"{name}/map",
        "scan_frame_id": f"{name}/base_scan",
        "fixed_frame": f"{name}/odom",
        "local_frame": f"{name}/odom",
        "global_frame": f"{name}/map",
        "local_costmap.local_costmap.ros__parameters.global_frame": f"{name}/odom",
        "bt_navigator.ros__parameters.wait_for_service_timeout": "8000",
        "bt_navigator.ros__parameters.default_server_timeout": "200",
    }
    robot_channels = {
        entry["ros_topic_name"][1:]: {
            **entry, "ros_topic_name": f"/{name}{entry['ros_topic_name']}",
            "gz_topic_name": f"/{name}{entry['ros_topic_name']}",
        } for entry in bridge_config if entry["ros_topic_name"] != "/clock"
    }
    if evaluate:
        robot_channels.update(evaluation_bridges(name))
    return [
        RegisterEventHandler(OnProcessExit(target_action=spawn, on_exit=stop_if_spawn_failed)),
        spawn,
        bridge(f"{name}_bridge", robot_channels),
        Node(
            package="robot_state_publisher", executable="robot_state_publisher",
            namespace=name, remappings=remaps, output="screen",
            parameters=[{
                "robot_description": robot_description, "use_sim_time": True,
                "frame_prefix": f"{name}/",
            }],
        ),
        Node(package="multi_robot_exploration", executable="mapping_scan", namespace=name),
        RegisterEventHandler(OnStateTransition(
            target_lifecycle_node=slam, start_state="configuring", goal_state="inactive",
            entities=[EmitEvent(event=ChangeState(
                lifecycle_node_matcher=matches_action(slam),
                transition_id=Transition.TRANSITION_ACTIVATE,
            ))],
        )),
        slam,
        EmitEvent(event=ChangeState(
            lifecycle_node_matcher=matches_action(slam),
            transition_id=Transition.TRANSITION_CONFIGURE,
        )),
        *navigation_actions(name, nav_frames, composed=True),
    ]


def start(context):
    project = get_package_share_path("multi_robot_bringup")
    upstream = get_package_share_path("turtlebot3_gazebo")
    spawn_file = project / "config/phase5_spawns.yaml"
    team = yaml.safe_load(spawn_file.read_text())["team_coordinator"]["ros__parameters"]
    bridge_config = yaml.safe_load((project / "config/phase1_bridge.yaml").read_text())
    mode = LaunchConfiguration("mode").perform(context)
    evidence = LaunchConfiguration("output_dir").perform(context)
    duration = float(LaunchConfiguration("duration_sim_s").perform(context))
    goal_budget = int(LaunchConfiguration("goals_per_robot").perform(context))
    video = LaunchConfiguration("visual_markers").perform(context) == "true"
    if not math.isfinite(duration) or duration < 0 or goal_budget < 1:
        raise ValueError("Duration must be finite and nonnegative, with a positive goal budget")
    evaluate = duration > 0
    world = project / "worlds/phase1_office.sdf"
    if evaluate:
        if not evidence:
            raise ValueError("Benchmarks require output_dir for evidence")
        Path(evidence).mkdir(parents=True, exist_ok=True)
        world = instrument_world(world, Path(evidence))
    if mode == "single":
        team = {key: values[:1] for key, values in team.items()}
    samples = int(LaunchConfiguration("scan_samples").perform(context))
    scan_range = float(LaunchConfiguration("scan_range").perform(context))
    if samples < 2 or not math.isfinite(scan_range) or scan_range <= 0.17:
        raise ValueError("LiDAR requires at least two rays and a range above 0.17 m")
    gz_args = ["gz", "sim", "--force-version", "10", "-r"]
    seed = LaunchConfiguration("seed").perform(context)
    if seed:
        gz_args.extend(["--seed", seed])
    if LaunchConfiguration("headless").perform(context) == "true":
        gz_args.extend(["-s", "--headless-rendering"])
    gazebo = ExecuteProcess(
        cmd=[*gz_args, str(world)], output="screen",
    )
    actions = [
        AppendEnvironmentVariable("GZ_SIM_RESOURCE_PATH", str(upstream / "models")),
        RegisterEventHandler(OnProcessExit(target_action=gazebo, on_exit=shutdown_once("Gazebo exited"))),
        gazebo,
        bridge("clock_bridge", {"clock": bridge_config[0]}),
    ]
    colors = ("0.02 0.33 0.95 1", "1.0 0.31 0.02 1")
    for index, (name, x, y, yaw) in enumerate(zip(
        team["robots"], team["spawn_x"], team["spawn_y"], team["spawn_yaw"], strict=True,
    )):
        actions.append(GroupAction(robot_actions(
            name, (x, y, yaw), upstream, samples, scan_range, bridge_config, evaluate,
            colors[index] if video else None,
        )))
    if evaluate:
        actions.append(Node(
            package="multi_robot_coordination", executable="evaluate", output="screen",
            parameters=[team, {
                "use_sim_time": True, "output_dir": evidence,
                "world_file": str(world),
            }],
        ))
    coordinator = Node(
        package="multi_robot_coordination", executable="coordinate", name="team_coordinator",
        condition=IfCondition(LaunchConfiguration("coordinate")), output="screen",
        parameters=[team, {
            "use_sim_time": True, "output_dir": ParameterValue(LaunchConfiguration("output_dir"), value_type=str),
            "mode": mode, "duration_sim_s": duration, "goals_per_robot": goal_budget,
        }],
    )
    return actions + [
        RegisterEventHandler(OnProcessExit(
            target_action=coordinator, on_exit=shutdown_once("Team coordinator exited"),
        )),
        coordinator,
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("headless", default_value="true", choices=["true", "false"]),
        DeclareLaunchArgument("coordinate", default_value="true", choices=["true", "false"]),
        DeclareLaunchArgument("scan_samples", default_value="360"),
        DeclareLaunchArgument("scan_range", default_value="3.0"),
        DeclareLaunchArgument("output_dir", default_value=""),
        DeclareLaunchArgument("mode", default_value="coordinated", choices=["single", "independent", "coordinated"]),
        DeclareLaunchArgument("duration_sim_s", default_value="0.0"),
        DeclareLaunchArgument("goals_per_robot", default_value="3"),
        DeclareLaunchArgument("visual_markers", default_value="false", choices=["true", "false"]),
        DeclareLaunchArgument("seed", default_value=""),
        OpaqueFunction(function=start),
    ])
