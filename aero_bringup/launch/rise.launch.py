"""Lab PC side of an apark_rise_controller experiment: viz and RViz.

    ros2 launch minimal_startup_air rise.launch.py namespace:=homebrew08

px4_telemetry runs on board next to the controller (apark_rise_controller
README), so by default it is NOT started here: a second copy would publish a
second autonomy_park/pose over Wi-Fi, and the controller refuses to fly (or
lands) when its pose or twist has more than one publisher. Use
telemetry:=here only when the controller itself runs on this PC (e.g. an
Astro, which cannot run px4_telemetry on board).

Replaces the per-vehicle <vehicle>_rise.launch.py files. To watch every
vehicle at once, use watch_all.launch.py.
"""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import LaunchConfigurationEquals
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    namespace = LaunchConfiguration('namespace')
    telemetry_share = get_package_share_directory('px4_telemetry')
    return LaunchDescription([
        DeclareLaunchArgument('namespace', description="Vehicle's MAVROS namespace, e.g. homebrew08"),
        DeclareLaunchArgument('telemetry', default_value='onboard', choices=['onboard', 'here'],
                              description="Where px4_telemetry runs: 'onboard' (not started here) or 'here'"),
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
            output='screen',
            condition=LaunchConfigurationEquals('telemetry', 'here'),
        ),
    ])
