"""Foxglove bridge, and the camera as JPEG for its Image panel.

The raw 640x480 colour stream is about 14 MB/s at 15 fps; as JPEG it is about 1 MB/s, at
14% of a Jetson core (1% while nobody is watching). RTAB-Map and the tag follower keep the
raw images.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    use_sim_time = ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)
    return LaunchDescription([
        DeclareLaunchArgument('address', default_value='127.0.0.1', description='Address the bridge listens on'),
        DeclareLaunchArgument('port', default_value='8765', description='Foxglove WebSocket port'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        Node(
            package='foxglove_bridge',
            executable='foxglove_bridge',
            name='foxglove_bridge',
            output='screen',
            parameters=[{
                'address': LaunchConfiguration('address'),
                'port': ParameterValue(LaunchConfiguration('port'), value_type=int),
                'send_buffer_limit': 100000000,
                'use_sim_time': use_sim_time,
            }],
            respawn=True,
            respawn_delay=2.0,
        ),
        # No output transport on the command line: image_transport then offers every installed
        # one and encodes only what has subscribers. Naming 'compressed' would encode all the time.
        # Its own namespace, so scripts/record_bag.sh can leave the copies out.
        Node(
            package='image_transport',
            executable='republish',
            name='camera_view',
            output='log',
            arguments=['raw'],
            parameters=[{'use_sim_time': use_sim_time}],
            remappings=[
                ('in', '/camera/image_raw'),
                ('out', '/camera_view/image_raw'),
                ('out/compressed', '/camera_view/image_raw/compressed'),
            ],
        ),
    ])
