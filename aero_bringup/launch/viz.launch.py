# SPDX-License-Identifier: MPL-2.0
"""The park's net in RViz, to watch a flight from the lab PC.

    ros2 launch aero_bringup viz.launch.py

Vehicles appear once their aero_px4_interface (on board or here) broadcasts
the autonomy_park -> <vehicle> transform. To also start a view-only
aero_px4_interface for every vehicle that has none, use watch.launch.py.
"""
from launch import LaunchDescription

from aero_bringup.launch_helpers import viz_nodes


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription(viz_nodes())
