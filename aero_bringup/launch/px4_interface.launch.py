# SPDX-License-Identifier: MPL-2.0
"""aero_px4_interface for one vehicle.

    ros2 launch aero_bringup px4_interface.launch.py vehicle:=homebrew08

On a Homebrew's Jetson (homebrew_docker starts it at boot), or on the lab PC
for a vehicle that cannot run it on board (an Astro), next to an offboard
program running there.
"""
from launch import LaunchContext, LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from aero_bringup.launch_helpers import px4_interface_node


def launch_setup(context: LaunchContext) -> list[Node]:
    return [px4_interface_node(LaunchConfiguration('vehicle').perform(context), sim=False)]


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription([
        DeclareLaunchArgument('vehicle', description="The vehicle's MAVROS namespace, e.g. homebrew08"),
        OpaqueFunction(function=launch_setup),
    ])
