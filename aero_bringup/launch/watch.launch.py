# SPDX-License-Identifier: MPL-2.0
"""Watch every real vehicle in RViz from the lab PC.

    ros2 launch aero_bringup watch.launch.py discovery_s:=3.0

At launch it looks at the ROS graph for discovery_s seconds and finds every
vehicle with a running MAVROS: namespaces homebrewNN and astroN with a
<namespace>/mavros/state topic. Simulated vehicles (any namespace containing
'sim') are skipped. It then starts the park viz and RViz once and, for each
vehicle that has no aero_px4_interface yet, a view-only one here so the
vehicle appears in RViz (aero_px4_interface broadcasts the
autonomy_park -> <namespace> transform).

The view-only copies publish autonomy_park/viz_pose and viz_twist, never
pose and twist, so they can never become a second position source for an
offboard program, and they never relay setpoints or act on the joystick. A
vehicle that already has an aero_px4_interface (on board) is shown through
that one.

Vehicles that start after this launch are not picked up: run it again. The
machine needs the discovery-server SUPER_CLIENT profile to see the whole
graph (homebrew_docker README, "Inspecting the ROS graph from the lab PC").
"""
import re
import time

from launch import LaunchContext, LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from aero_bringup.launch_helpers import px4_interface_node, viz_nodes

VEHICLE_STATE_TOPIC = re.compile(r'^/((?:homebrew|astro)\d+)/mavros/state$')


def find_vehicles(discovery_s: float) -> dict[str, bool]:
    """Return {namespace: has its own aero_px4_interface} for real vehicles running MAVROS."""
    import rclpy
    context = rclpy.Context()
    rclpy.init(context=context)
    node = rclpy.create_node('watch_discovery', context=context)
    try:
        time.sleep(discovery_s)
        vehicles: dict[str, bool] = {}
        for topic, _ in node.get_topic_names_and_types():
            match = VEHICLE_STATE_TOPIC.match(topic)
            if not match or 'sim' in match.group(1).lower():
                continue
            namespace = match.group(1)
            vehicles[namespace] = bool(node.get_publishers_info_by_topic(f'/{namespace}/autonomy_park/pose'))
        return vehicles
    finally:
        node.destroy_node()
        rclpy.shutdown(context=context)


def launch_setup(context: LaunchContext) -> list[LogInfo | Node]:
    vehicles = find_vehicles(float(LaunchConfiguration('discovery_s').perform(context)))
    summary = ', '.join(f'{ns} ({"own aero_px4_interface" if has else "view-only aero_px4_interface started here"})'
                        for ns, has in sorted(vehicles.items())) or 'none'
    actions: list[LogInfo | Node] = [LogInfo(msg=f'watch: found {len(vehicles)} vehicle(s): {summary}')]
    actions += [px4_interface_node(ns, sim=False, view_only=True)
                for ns, has_interface in sorted(vehicles.items()) if not has_interface]
    return actions


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription([
        DeclareLaunchArgument('discovery_s', description='Seconds to wait for discovery before listing vehicles'),
        *viz_nodes(),
        OpaqueFunction(function=launch_setup),
    ])
