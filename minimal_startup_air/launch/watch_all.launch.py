"""Watch every real vehicle in RViz from the lab PC.

    ros2 launch minimal_startup_air watch_all.launch.py

At launch it looks at the ROS graph for a few seconds (discovery_s) and
finds every vehicle with a running MAVROS: namespaces homebrewNN and astroN
with a <namespace>/mavros/state topic. Simulated vehicles (any namespace
containing 'sim') are skipped. It then starts the park viz and RViz once,
and, for each vehicle that has no px4_telemetry yet, a px4_telemetry here so
the vehicle appears in RViz (px4_telemetry broadcasts the shared /tf, frame
autonomy_park -> <namespace>).

These viewing copies publish their pose and twist as autonomy_park/viz_pose
and autonomy_park/viz_twist, never autonomy_park/pose and twist, so they can
never become a second position source for a controller (apark_rise_node
lands if its pose has two publishers), and run with relay_setpoints false,
so they never relay commands to the vehicle. A vehicle that already has a
px4_telemetry (e.g. on board for a RISE run) is shown through that one.

Vehicles that start after this launch are not picked up: run it again. The
machine needs the discovery-server SUPER_CLIENT profile to see the whole
graph (homebrew_docker README, "Inspecting the ROS graph from the lab PC").
"""
import os
import re
import time

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

VEHICLE_STATE_TOPIC = re.compile(r'^/((?:homebrew|astro)\d+)/mavros/state$')


def find_vehicles(discovery_s: float):
    """Return {namespace: has_telemetry} for real vehicles running MAVROS."""
    import rclpy
    context = rclpy.Context()
    rclpy.init(context=context)
    node = rclpy.create_node('watch_all_discovery', context=context)
    try:
        time.sleep(discovery_s)
        vehicles = {}
        for topic, _ in node.get_topic_names_and_types():
            match = VEHICLE_STATE_TOPIC.match(topic)
            if not match or 'sim' in match.group(1).lower():
                continue
            ns = match.group(1)
            vehicles[ns] = bool(node.get_publishers_info_by_topic(f'/{ns}/autonomy_park/pose'))
        return vehicles
    finally:
        node.destroy_node()
        rclpy.shutdown(context=context)


def launch_setup(context):
    discovery_s = float(LaunchConfiguration('discovery_s').perform(context))
    vehicles = find_vehicles(discovery_s)
    telemetry_share = get_package_share_directory('px4_telemetry')
    actions = [LogInfo(msg=f'watch_all: found {len(vehicles)} vehicle(s): '
                           + (', '.join(f'{ns} ({"own px4_telemetry" if has else "px4_telemetry started here"})'
                                        for ns, has in sorted(vehicles.items())) or 'none'))]
    for ns, has_telemetry in sorted(vehicles.items()):
        if has_telemetry:
            continue
        actions.append(Node(
            package='px4_telemetry',
            executable='px4_telemetry_node',
            name='px4_telemetry_viz',
            namespace=ns,
            parameters=[os.path.join(telemetry_share, 'param', 'park_coordinates.yaml'),
                        {'relay_setpoints': False}],
            remappings=[('autonomy_park/pose', 'autonomy_park/viz_pose'),
                        ('autonomy_park/twist', 'autonomy_park/viz_twist')],
            output='screen'))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('discovery_s', default_value='3.0',
                              description='Seconds to wait for discovery before listing vehicles'),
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
        OpaqueFunction(function=launch_setup),
    ])
