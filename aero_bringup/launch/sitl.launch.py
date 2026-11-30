# SPDX-License-Identifier: MPL-2.0
"""The Gazebo SITL vehicle's stack (homebrew_sim_0, from autonomy_park_sitl).

    ros2 launch aero_bringup sitl.launch.py teleop:=false
    ros2 launch aero_bringup sitl.launch.py teleop:=true

MAVROS and aero_px4_interface (with the SITL ground height,
park_frame_sim.yaml). teleop:=true adds the controller and aero_teleop.
Leave it false for an offboard program: aero_teleop streams velocity
setpoints all the time, which PX4 would mix with the program's.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchContext, LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import AnyLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from aero_bringup.launch_helpers import SIM_VEHICLE, joystick_nodes, px4_interface_node, teleop_node


def launch_setup(context: LaunchContext) -> list[Node]:
    if LaunchConfiguration('teleop').perform(context) == 'true':
        return joystick_nodes([SIM_VEHICLE]) + [teleop_node(SIM_VEHICLE, [SIM_VEHICLE])]
    return []


def generate_launch_description() -> LaunchDescription:
    mavros_dir = get_package_share_directory('mavros')
    return LaunchDescription([
        DeclareLaunchArgument('teleop', choices=['true', 'false'],
                              description='Add the controller and aero_teleop'),
        IncludeLaunchDescription(
            AnyLaunchDescriptionSource(os.path.join(mavros_dir, 'launch', 'node.launch')),
            launch_arguments={
                'pluginlists_yaml': os.path.join(mavros_dir, 'launch', 'px4_pluginlists.yaml'),
                'config_yaml': os.path.join(mavros_dir, 'launch', 'px4_config.yaml'),
                'fcu_url': 'udp://:14540@127.0.0.1:14580',
                'gcs_url': '',
                'tgt_system': '1',
                'tgt_component': '1',
                'log_output': 'screen',
                'fcu_protocol': 'v2.0',
                'respawn_mavros': 'false',
                'namespace': SIM_VEHICLE,
            }.items(),
        ),
        px4_interface_node(SIM_VEHICLE, sim=True),
        OpaqueFunction(function=launch_setup),
    ])
