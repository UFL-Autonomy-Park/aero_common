# SPDX-License-Identifier: MPL-2.0
"""Teleop from the lab PC: one controller for one or more vehicles.

    ros2 launch aero_bringup teleop.launch.py vehicles:=homebrew08
    ros2 launch aero_bringup teleop.launch.py vehicles:=homebrew08,homebrew09 px4_interface:=here

Starts the park viz and RViz, joy_node, joy_router (R1 switches the vehicle
the controller flies), and aero_teleop for each vehicle, whose barrier
functions treat the other vehicles as obstacles.

px4_interface: where each vehicle's aero_px4_interface runs. 'onboard' (a
Homebrew, which runs it on its Jetson): not started here. 'here': started
here, for a vehicle that cannot run it on board (an Astro). Never both: two
copies for one vehicle both stop relaying (README, "One relay per vehicle").
"""
from launch import LaunchContext, LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from aero_bringup.launch_helpers import joystick_nodes, px4_interface_node, teleop_node, viz_nodes


def launch_setup(context: LaunchContext) -> list[Node]:
    vehicles = [v for v in LaunchConfiguration('vehicles').perform(context).split(',') if v]
    here = LaunchConfiguration('px4_interface').perform(context) == 'here'
    nodes = viz_nodes() + joystick_nodes(vehicles)
    for vehicle in vehicles:
        nodes.append(teleop_node(vehicle, vehicles))
        if here:
            nodes.append(px4_interface_node(vehicle, sim=False))
    return nodes


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription([
        DeclareLaunchArgument('vehicles', description='Comma-separated MAVROS namespaces, e.g. homebrew08,homebrew09'),
        DeclareLaunchArgument('px4_interface', choices=['onboard', 'here'],
                              description="Where each vehicle's aero_px4_interface runs"),
        OpaqueFunction(function=launch_setup),
    ])
