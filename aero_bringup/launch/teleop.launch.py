"""Teleop for one vehicle from the lab PC: viz, RViz, px4_telemetry, joy, px4_teleop.

    ros2 launch minimal_startup_air teleop.launch.py namespace:=homebrew08

Replaces the per-vehicle <vehicle>_teleop.launch.py files (identical apart
from the namespace).
"""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    namespace = LaunchConfiguration('namespace')
    telemetry_share = get_package_share_directory('px4_telemetry')
    return LaunchDescription([
        DeclareLaunchArgument('namespace', description="Vehicle's MAVROS namespace, e.g. homebrew08 or astro1"),
        Node(
            package='autonomy_park_viz',
            executable='autonomy_park_viz_node',
            name='autonomy_park_viz_node',
            namespace='autonomy_park_viz',
            parameters=[os.path.join(get_package_share_directory('autonomy_park_viz'), 'param', 'park_geometry.yaml')],
            output='screen'
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            arguments=['-d', os.path.join(get_package_share_directory('autonomy_park_viz'), 'rviz', 'autonomy_park.rviz')]
        ),
        Node(
            package='px4_telemetry',
            executable='px4_telemetry_node',
            name='px4_telemetry_node',
            namespace=namespace,
            parameters=[os.path.join(telemetry_share, 'param', 'park_coordinates.yaml'),
                        os.path.join(telemetry_share, 'param', 'button_config.yaml')],
            output='screen'
        ),
        Node(
            package='joy',
            executable='joy_node',
            name='joy_node',
            namespace=namespace,
            parameters=[os.path.join(telemetry_share, 'param', 'joy_config.yaml')],
            output='screen'
        ),
        Node(
            package='px4_teleop',
            executable='px4_teleop_node',
            name='px4_teleop_node',
            namespace=namespace,
            parameters=[
                os.path.join(get_package_share_directory('px4_teleop'), 'param', 'teleop_config.yaml'),
                os.path.join(get_package_share_directory('px4_safety_lib'), 'param', 'safety_config.yaml'),
                os.path.join(get_package_share_directory('px4_teleop'), 'param', 'sim_obstacles.yaml'),
            ],
            output='screen'
        ),
    ])
