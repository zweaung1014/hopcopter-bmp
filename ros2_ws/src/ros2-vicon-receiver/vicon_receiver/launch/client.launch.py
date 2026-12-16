from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():

    # Vicon PC address; override with: ros2 launch vicon_receiver client.launch.py hostname:=<address>
    hostname = DeclareLaunchArgument('hostname', default_value='192.168.10.2',
                                     description='Vicon DataStream server address')
    buffer_size = 1024
    topic_namespace = 'vicon'

    return LaunchDescription([
        hostname,
        Node(
            package='vicon_receiver', executable='vicon_client', output='screen',
            parameters=[{'hostname': LaunchConfiguration('hostname'),
                         'buffer_size': buffer_size, 'namespace': topic_namespace}]
        )])
