from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = Path(get_package_share_directory('fw_mid_bringup'))
    return LaunchDescription([
        DeclareLaunchArgument(
            'params_file', default_value=str(share / 'config' / 'astra_mini_s.yaml'),
            description='Astra Mini S parameters; serial_number must be a quoted string.',
        ),
        Node(
            package='astra_camera', executable='astra_camera_node',
            namespace='camera', name='camera',
            parameters=[LaunchConfiguration('params_file')], output='screen',
        ),
    ])
