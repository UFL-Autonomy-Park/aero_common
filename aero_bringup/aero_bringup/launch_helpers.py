# SPDX-License-Identifier: MPL-2.0
"""Node definitions shared by aero_bringup's launch files.

Every parameter comes from a file in aero_bringup/config (or, where it is
per launch, from here). The nodes have no parameter defaults and refuse
parameters they do not know (aero_parameters), so a missing or misspelled
one stops the launch with the parameter's name.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch_ros.actions import Node

SIM_VEHICLE = 'homebrew_sim_0'


def config(name: str) -> str:
    """Path of aero_bringup/config/<name>."""
    return os.path.join(get_package_share_directory('aero_bringup'), 'config', name)


def px4_interface_node(vehicle: str, sim: bool, view_only: bool = False) -> Node:
    """aero_px4_interface for one vehicle.

    sim adds the SITL ground height (park_frame_sim.yaml). A view-only copy
    publishes autonomy_park/viz_pose and viz_twist instead of pose and twist,
    so it can never feed a controller, and never relays setpoints or acts on
    the joystick.
    """
    parameters: list = [config('park_frame.yaml')]
    if sim:
        parameters.append(config('park_frame_sim.yaml'))
    parameters += [config('dualsense.yaml'), {'relay_setpoints': not view_only}]
    remappings = ([('autonomy_park/pose', 'autonomy_park/viz_pose'),
                   ('autonomy_park/twist', 'autonomy_park/viz_twist')] if view_only else [])
    return Node(package='aero_px4_interface', executable='px4_interface_node', name='px4_interface',
                namespace=vehicle, parameters=parameters, remappings=remappings, output='screen')


def joystick_nodes(vehicles: list[str]) -> list[Node]:
    """One controller for all vehicles: joy_node, and joy_router to route it.

    R1 switches the vehicle the controller flies (dualsense.yaml).
    """
    return [
        Node(package='joy', executable='joy_node', name='joy',
             parameters=[config('dualsense.yaml')], output='screen'),
        Node(package='aero_teleop', executable='joy_router_node', name='joy_router',
             parameters=[config('dualsense.yaml'), {'vehicles': vehicles}], output='screen'),
    ]


def teleop_node(vehicle: str, vehicles: list[str]) -> Node:
    """aero_teleop for one vehicle; the other vehicles are its obstacles."""
    obstacles = ','.join(v for v in vehicles if v != vehicle)
    return Node(package='aero_teleop', executable='teleop_node', name='teleop', namespace=vehicle,
                parameters=[config('dualsense.yaml'), config('teleop.yaml'), config('enclosure.yaml'),
                            config('barrier_functions.yaml'),
                            {'barrier_functions.obstacle_vehicles': obstacles}],
                output='screen')


def viz_nodes() -> list[Node]:
    """The park's net (aero_viz) and RViz."""
    return [
        Node(package='aero_viz', executable='park_viz_node', name='park_viz', namespace='park_viz',
             parameters=[config('park_geometry.yaml')], output='screen'),
        Node(package='rviz2', executable='rviz2', name='rviz2',
             arguments=['-d', os.path.join(get_package_share_directory('aero_viz'), 'rviz', 'autonomy_park.rviz')]),
    ]
