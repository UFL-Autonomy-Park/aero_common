import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import AnyLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

def generate_launch_description():
    # Get MAVROS XML launch file (even if it lacks .xml extension)
    mavros_dir = get_package_share_directory('mavros')
    mavros_launch = os.path.join(mavros_dir, 'launch', 'node.launch')

    NAMESPACE = 'homebrew_sim_0'
    
    return LaunchDescription([
        # teleop:=false for an apark_rise_controller run: px4_teleop streams
        # velocity setpoints all the time, which PX4 would mix with the
        # controller's (its single_commander check refuses to fly)
        DeclareLaunchArgument('teleop', default_value='true', choices=['true', 'false'],
                              description='Start joy and px4_teleop'),
        # Include MAVROS launch file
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
                        os.path.join(get_package_share_directory('px4_telemetry'), 'param', 'button_config.yaml'),
                        # Gazebo SITL: PX4's frame is already park-aligned (px4_telemetry README)
                        {'sim_mode': True},
            ],
            output='screen'
        ),
        Node(
            package='joy',
            executable='joy_node',
            name='joy_node',
            namespace=NAMESPACE,
            parameters=[os.path.join(get_package_share_directory('px4_telemetry'), 'param', 'joy_config.yaml')],
            output='screen',
            condition=IfCondition(LaunchConfiguration('teleop')),
        ),
        Node(
            package='px4_teleop',
            executable='px4_teleop_node',
            name='px4_teleop_node',
            namespace=NAMESPACE,
            parameters=[
                os.path.join(get_package_share_directory('px4_teleop'), 'param', 'teleop_config.yaml'),
                os.path.join(get_package_share_directory('px4_safety_lib'), 'param', 'safety_config.yaml'),
                os.path.join(get_package_share_directory('px4_teleop'), 'param', 'sim_obstacles.yaml'),
                os.path.join(get_package_share_directory('px4_teleop'), 'param', 'button_config.yaml'),
            ],
            output='screen',
            condition=IfCondition(LaunchConfiguration('teleop')),
        )
    ])
