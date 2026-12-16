import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, GroupAction, RegisterEventHandler, TimerAction
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, SetParameter
from webots_ros2_driver.wait_for_controller_connection import WaitForControllerConnection
from webots_ros2_driver.webots_controller import WebotsController
from webots_ros2_driver.webots_launcher import WebotsLauncher


def generate_launch_description():
    package_dir = get_package_share_directory('practice06')
    turtlebot_dir = get_package_share_directory('webots_ros2_turtlebot')
    use_sim_time = LaunchConfiguration('use_sim_time', default=True)
    params = os.path.join(package_dir, 'config', 'nav2_params.yaml')
    world = os.path.join(package_dir, 'worlds', 'my_world.wbt')
    webots = WebotsLauncher(
        world=world, mode=LaunchConfiguration('mode'),
        gui=LaunchConfiguration('webots_gui'), ros2_supervisor=False,
    )

    state_publisher = Node(
        package='robot_state_publisher', executable='robot_state_publisher',
        output='screen', parameters=[{
            'robot_description': (Path(package_dir) / 'urdf' / 'turtlebot.urdf').read_text(),
            'use_sim_time': use_sim_time,
        }],
    )
    footprint = Node(
        package='tf2_ros', executable='static_transform_publisher', output='screen',
        arguments=['0', '0', '0', '0', '0', '0', 'base_link', 'base_footprint'],
    )
    supervisor = WebotsController(
        robot_name='ground_truth_supervisor', respawn=True,
        parameters=[{
            'robot_description': os.path.join(package_dir, 'urdf', 'ground_truth_supervisor.urdf'),
            'use_sim_time': use_sim_time,
        }],
    )
    robot = WebotsController(
        robot_name='TurtleBot3Burger', respawn=True,
        parameters=[{
            'robot_description': os.path.join(turtlebot_dir, 'resource', 'turtlebot_webots.urdf'),
            'use_sim_time': use_sim_time, 'set_robot_state_publisher': True,
        }, os.path.join(turtlebot_dir, 'resource', 'ros2control.yml')],
        remappings=[('/diffdrive_controller/cmd_vel', '/cmd_vel'),
                    ('/diffdrive_controller/odom', '/odom')],
    )
    timeout = ['--controller-manager-timeout', '50']
    diffdrive = Node(
        package='controller_manager', executable='spawner', output='screen',
        arguments=['diffdrive_controller',
                   '--controller-ros-args=-p diffdrive_controller:wheel_separation_multiplier:=1.112'] + timeout,
    )
    joints = Node(
        package='controller_manager', executable='spawner', output='screen',
        arguments=['joint_state_broadcaster'] + timeout,
    )
    waiting = WaitForControllerConnection(
        target_driver=robot,
        nodes_to_start=[
            TimerAction(period=2.0, actions=[diffdrive]),
            TimerAction(period=3.0, actions=[joints]),
        ],
    )

    map_file = os.path.join(package_dir, 'maps', 'reference.yaml')
    bt_dir = os.path.join(package_dir, 'behavior_trees')
    servers = [
        ('nav2_map_server', 'map_server', {'yaml_filename': map_file}),
        ('nav2_amcl', 'amcl', {}),
        ('nav2_planner', 'planner_server', {}),
        ('nav2_controller', 'controller_server', {}),
        ('nav2_behaviors', 'behavior_server', {}),
        ('nav2_bt_navigator', 'bt_navigator', {
            'default_nav_to_pose_bt_xml': os.path.join(
                bt_dir, 'navigate_to_pose_w_replanning_and_recovery.xml'),
            'default_nav_through_poses_bt_xml': os.path.join(
                bt_dir, 'navigate_through_poses_w_replanning_and_recovery.xml'),
        }),
    ]
    navigation = GroupAction([
        SetParameter(name='use_sim_time', value=use_sim_time),
        *[
            Node(package=package, executable=name, name=name, output='screen',
                 parameters=[params, overrides])
            for package, name, overrides in servers
        ],
        Node(
            package='nav2_lifecycle_manager',
            executable='lifecycle_manager',
            name='lifecycle_manager_navigation',
            output='screen',
            parameters=[{
                'autostart': True,
                'node_names': [name for _, name, _ in servers],
            }],
        ),
    ])
    rviz = Node(
        package='rviz2', executable='rviz2', name='rviz2', output='screen',
        arguments=['-d', os.path.join(package_dir, 'rviz', 'config.rviz')],
        parameters=[{'use_sim_time': use_sim_time}],
        condition=IfCondition(LaunchConfiguration('use_rviz')),
    )
    return LaunchDescription([
        DeclareLaunchArgument('mode', default_value='realtime'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('use_rviz', default_value='true'),
        DeclareLaunchArgument('webots_gui', default_value=LaunchConfiguration('use_rviz')),
        webots, state_publisher, footprint, supervisor, robot, waiting,
        navigation, rviz,
        RegisterEventHandler(OnProcessExit(target_action=webots, on_exit=[EmitEvent(event=Shutdown())])),
    ])
