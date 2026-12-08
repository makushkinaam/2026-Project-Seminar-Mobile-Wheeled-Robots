import os
from pathlib import Path

import launch
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, RegisterEventHandler
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
from webots_ros2_driver.webots_launcher import WebotsLauncher
from webots_ros2_driver.webots_controller import WebotsController
from webots_ros2_driver.wait_for_controller_connection import (
    WaitForControllerConnection,
)


def generate_launch_description():
    package_dir = get_package_share_directory("practice05")
    slam_toolbox_dir = get_package_share_directory("slam_toolbox")

    run = LaunchConfiguration("run")
    mode = LaunchConfiguration("mode")
    use_rviz = LaunchConfiguration("use_rviz")
    use_sim_time = LaunchConfiguration("use_sim_time", default=True)

    slam_config = PythonExpression([
        "'slam_toolbox_params_tuned.yaml' if '", run,
        "' == 'tuned_0' else 'slam_toolbox_params.yaml'",
    ])
    slam_params_file = PathJoinSubstitution([package_dir, "config", slam_config])
    bag = PathJoinSubstitution([LaunchConfiguration("bags_dir"), run])

    webots = WebotsLauncher(
        world=PathJoinSubstitution([package_dir, "worlds", "my_world.wbt"]),
        mode=mode,
        gui=LaunchConfiguration("gui"),
        ros2_supervisor=False,
    )

    rviz = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="screen",
        arguments=["-d", os.path.join(package_dir, "rviz", "config.rviz")],
        parameters=[{"use_sim_time": use_sim_time}],
        condition=IfCondition(use_rviz),
    )

    robot_description_path = os.path.join(package_dir, "urdf", "turtlebot.urdf")
    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        output="screen",
        parameters=[{
            "robot_description": Path(robot_description_path).read_text(),
            "use_sim_time": use_sim_time,
        }],
    )

    world_publisher = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        output="screen",
        arguments=["--y", "-2.4", "--frame-id", "world", "--child-frame-id", "map"],
    )

    map_server = Node(
        package="nav2_map_server",
        executable="map_server",
        name="map_server",
        output="screen",
        parameters=[
            {
                "use_sim_time": use_sim_time,
                "yaml_filename": os.path.join(package_dir, "maps", "reference.yaml"),
                "topic_name": "reference_map",
                "frame_id": "world",
            }
        ],
    )

    slam = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(slam_toolbox_dir, "launch", "online_async_launch.py")
        ),
        launch_arguments={
            "use_sim_time": use_sim_time,
            "slam_params_file": slam_params_file,
            "use_lifecycle_manager": "true",
        }.items(),
    )

    lifecycle = Node(
        package="nav2_lifecycle_manager",
        executable="lifecycle_manager",
        name="lifecycle_manager",
        output="screen",
        parameters=[
            {
                "use_sim_time": use_sim_time,
                "autostart": True,
                "node_names": ["map_server", "slam_toolbox"],
            }
        ],
    )

    supervisor_driver = WebotsController(
        robot_name="ground_truth_supervisor",
        parameters=[
            {
                "robot_description": os.path.join(
                    package_dir, "urdf", "ground_truth_supervisor.urdf"
                ),
                "use_sim_time": use_sim_time,
            }
        ],
    )

    # ROS control spawners
    controller_manager_timeout = ["--controller-manager-timeout", "90"]

    diffdrive_controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        output="screen",
        arguments=["diffdrive_controller"] + controller_manager_timeout,
    )
    joint_state_broadcaster_spawner = Node(
        package="controller_manager",
        executable="spawner",
        output="screen",
        arguments=["joint_state_broadcaster"] + controller_manager_timeout,
    )
    ros_control_spawners = [
        diffdrive_controller_spawner,
        joint_state_broadcaster_spawner,
    ]

    ros2_control_params = os.path.join(package_dir, "config", "control.yaml")
    turtlebot_driver = WebotsController(
        robot_name="TurtleBot3Burger",
        parameters=[
            {
                "robot_description": robot_description_path,
                "use_sim_time": use_sim_time,
            },
            ros2_control_params,
        ],
        remappings=[
            ("/diffdrive_controller/cmd_vel", "/cmd_vel"),
            ("/diffdrive_controller/odom", "/odom"),
        ],
    )

    wait_for_map = ExecuteProcess(
        cmd=[
            "ros2", "topic", "echo", "--once", "--qos-durability", "transient_local",
            "--field", "info.resolution", "/map", "nav_msgs/msg/OccupancyGrid",
        ],
        output="screen",
    )
    velocity_publisher = ExecuteProcess(
        cmd=[
            "ros2", "topic", "pub", "--use-sim-time", "--rate", "10",
            "--print", "0", "--times", "3108", "--wait-matching-subscriptions", "2",
            "/cmd_vel", "geometry_msgs/msg/TwistStamped",
            "{header: {stamp: now, frame_id: base_link}, "
            "twist: {linear: {x: 0.2}, angular: {z: 0.08333333333333333}}}",
        ],
        name="velocity_publisher",
        output="screen",
    )
    recorder = ExecuteProcess(
        cmd=[
            "ros2", "bag", "record", "--use-sim-time", "--storage", "mcap",
            "--storage-preset-profile", "zstd_fast", "-o", bag, "--topics",
            "/clock", "/tf", "/tf_static", "/odom", "/map", "/cmd_vel",
        ],
        output="screen",
    )

    # Wait for the simulation to be ready to start control nodes
    waiting_nodes = WaitForControllerConnection(
        target_driver=turtlebot_driver, nodes_to_start=ros_control_spawners
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "run",
                default_value="base_0",
                choices=["base_0", "base_002", "base_01", "tuned_0"],
            ),
            DeclareLaunchArgument("bags_dir", default_value="bags"),
            DeclareLaunchArgument("gui", default_value="true", choices=["true", "false"]),
            DeclareLaunchArgument(
                "mode",
                default_value="realtime",
                description="Webots startup mode",
            ),
            DeclareLaunchArgument(
                "use_rviz",
                default_value="true",
                description="Start RViz with the SLAM configuration",
            ),
            RegisterEventHandler(
                OnProcessExit(target_action=wait_for_map, on_exit=[velocity_publisher])
            ),
            waiting_nodes,
            webots,
            recorder,
            robot_state_publisher,
            world_publisher,
            map_server,
            slam,
            lifecycle,
            supervisor_driver,
            turtlebot_driver,
            wait_for_map,
            rviz,
            # This action will kill all nodes once the Webots simulation has exited
            launch.actions.RegisterEventHandler(
                event_handler=launch.event_handlers.OnProcessExit(
                    target_action=webots,
                    on_exit=[
                        launch.actions.EmitEvent(event=launch.events.Shutdown())
                    ],
                )
            ),
        ]
    )
