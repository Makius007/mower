import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    port = LaunchConfiguration('port')
    xacro_file = os.path.join(get_package_share_directory('mower_description'),
                              'urdf', 'mower.urdf.xacro')
    robot_description = ParameterValue(Command(['xacro ', xacro_file]), value_type=str)

    return LaunchDescription([
        DeclareLaunchArgument('port', default_value='/dev/ttyACM0'),

        Node(package='mower_controller', executable='esp_bridge.py', name='esp_bridge',
             parameters=[{'port': port, 'use_sim_time': False}], output='screen'),

        Node(package='mower_controller', executable='drive_node.py', name='drive_node',
             parameters=[{'use_sim_time': False, 'publish_tf': True}], output='screen'),

        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': robot_description, 'use_sim_time': False}]),
    ])
