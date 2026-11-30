"""Sensor-only bringup. Intentionally contains no chassis or velocity publishers."""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _include(package, entry, **kwargs):
    path = Path(get_package_share_directory(package)) / 'launch' / entry
    return IncludeLaunchDescription(PythonLaunchDescriptionSource(str(path)), **kwargs)


def generate_launch_description():
    share = Path(get_package_share_directory('fw_mid_bringup'))
    actions = [
        DeclareLaunchArgument('extrinsics_file', default_value=str(share / 'config' / 'sensor_extrinsics.yaml')),
        DeclareLaunchArgument('allow_approximate', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('rviz', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('start_camera', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('start_lidar', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('start_imu', default_value='true', choices=['true', 'false']),
        _include('fw_mid_bringup', 'sensor_extrinsics.launch.py', launch_arguments={
            'extrinsics_file': LaunchConfiguration('extrinsics_file'),
            'allow_approximate': LaunchConfiguration('allow_approximate'),
        }.items()),
        _include('fw_mid_bringup', 'astra_mini_s.launch.py', condition=IfCondition(LaunchConfiguration('start_camera'))),
        _include('lslidar_driver', 'lslidar_cx_launch.py', condition=IfCondition(LaunchConfiguration('start_lidar'))),
        _include('yesense_std_ros2', 'yesense_node.launch.py', condition=IfCondition(LaunchConfiguration('start_imu'))),
        Node(package='rviz2', executable='rviz2', arguments=['-d', str(share / 'rviz' / 'astra_mini_s.rviz')],
             condition=IfCondition(LaunchConfiguration('rviz')), output='screen'),
    ]
    return LaunchDescription(actions)
