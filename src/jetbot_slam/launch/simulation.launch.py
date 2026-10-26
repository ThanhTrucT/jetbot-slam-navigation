import os

import launch
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
from webots_ros2_driver.webots_controller import WebotsController
from webots_ros2_driver.webots_launcher import WebotsLauncher


def generate_launch_description():
    package_dir = get_package_share_directory('jetbot_slam')
    world = os.path.join(package_dir, 'worlds', 'jetbot_room.wbt')
    robot_description = os.path.join(package_dir, 'resource', 'jetbot_webots.urdf')

    webots = WebotsLauncher(world=world, ros2_supervisor=True)
    driver = WebotsController(
        robot_name='JetBot',
        parameters=[{
            'robot_description': robot_description,
            'use_sim_time': True,
        }],
        remappings=[
            ('/JetBot/scan', '/scan'),
            ('/JetBot/scan/point_cloud', '/scan/point_cloud'),
        ],
        respawn=True,
    )

    shutdown = launch.actions.RegisterEventHandler(
        launch.event_handlers.OnProcessExit(
            target_action=webots,
            on_exit=[launch.actions.EmitEvent(event=launch.events.Shutdown())],
        )
    )

    scan_transform = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='base_to_scan',
        arguments=[
            '--x', '0', '--y', '0', '--z', '0.1125',
            '--yaw', '0', '--pitch', '0', '--roll', '0',
            '--frame-id', 'base_link', '--child-frame-id', 'scan',
        ],
        parameters=[{'use_sim_time': True}],
    )

    return LaunchDescription([
        webots,
        webots._supervisor,
        driver,
        scan_transform,
        shutdown,
    ])
