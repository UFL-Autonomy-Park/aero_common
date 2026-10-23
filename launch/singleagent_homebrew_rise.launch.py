import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import AnyLaunchDescriptionSource

def generate_launch_description():
    # The Gazebo SITL stack for an apark_rise_controller run: MAVROS and
    # px4_telemetry only. No joy or px4_teleop: px4_teleop streams velocity
    # setpoints all the time, which PX4 would mix with the controller's (its
    # single_commander check refuses to fly). Teleop flights use
    # singleagent_homebrew_teleop.launch.py.
    mavros_dir = get_package_share_directory('mavros')
    mavros_launch = os.path.join(mavros_dir, 'launch', 'node.launch')

    NAMESPACE = 'homebrew_sim_0'

    return LaunchDescription([
        IncludeLaunchDescription(
            AnyLaunchDescriptionSource(mavros_launch),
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
                'namespace': NAMESPACE
            }.items()
        ),
        Node(
            package='px4_telemetry',
            executable='px4_telemetry_node',
            name='px4_telemetry_node',
            namespace=NAMESPACE,
            parameters=[os.path.join(get_package_share_directory('px4_telemetry'), 'param', 'park_coordinates.yaml'),
                        # Gazebo SITL: PX4's frame is already park-aligned (px4_telemetry README)
                        {'sim_mode': True},
            ],
            output='screen'
        ),
    ])
