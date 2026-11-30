"""Publish mounting transforms, explicitly gating unverified preview poses."""
import math
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import yaml


SENSOR_FRAMES = ('laser_link', 'imu_link', 'camera_link')


def _read_triplet(pose, key, frame):
    values = pose.get(key) if isinstance(pose, dict) else None
    if (
        not isinstance(values, list)
        or len(values) != 3
        or not all(type(v) in (int, float) and math.isfinite(v) for v in values)
    ):
        raise ValueError(f'{frame}.{key}: enter three finite measured numbers (no nulls).')
    return [str(value) for value in values]


def _load_extrinsics(path, allow_approximate=False):
    config = yaml.safe_load(Path(path).read_text(encoding='utf-8'))
    allowed = set(SENSOR_FRAMES) | {'calibration'}
    if (
        not isinstance(config, dict)
        or not config.keys() <= allowed
    ):
        raise ValueError('Expected laser_link, imu_link, optional camera_link and calibration.')
    metadata = config.get('calibration', {})
    if not isinstance(metadata, dict):
        raise ValueError('calibration must be a mapping.')
    status = metadata.get('status', 'measured')
    if status not in ('measured', 'photo_initial', 'lidar_run01_preview'):
        raise ValueError(f'Unknown calibration.status: {status}')
    if status == 'lidar_run01_preview':
        if set(config) != {'laser_link', 'calibration'}:
            raise ValueError('run01 preview must contain only laser_link and calibration.')
        if not allow_approximate:
            raise ValueError('run01 is NOT calibrated; set allow_approximate:=true for stationary RViz only.')
    elif not {'laser_link', 'imu_link'} <= config.keys():
        raise ValueError('Expected both laser_link and imu_link for this profile.')
    if status == 'photo_initial' and not allow_approximate:
        raise ValueError(
            'Photo estimates are NOT calibrated. For stationary RViz inspection only, '
            'explicitly set allow_approximate:=true. Do not navigate with these values.'
        )
    poses = []
    for frame in SENSOR_FRAMES:
        if frame not in config:
            continue
        pose = config[frame]
        if not isinstance(pose, dict) or set(pose) != {'xyz', 'rpy'}:
            raise ValueError(f'{frame}: expected exactly xyz and rpy.')
        poses.append((frame, _read_triplet(pose, 'xyz', frame), _read_triplet(pose, 'rpy', frame)))
    return status, poses


def _publish_extrinsics(context):
    path = Path(LaunchConfiguration('extrinsics_file').perform(context)).expanduser()
    allow = LaunchConfiguration('allow_approximate').perform(context).lower() in ('true', '1')
    status, poses = _load_extrinsics(path, allow)
    actions = [LogInfo(msg=f'Mounting transforms from {path} (status={status}).')]
    if status == 'photo_initial':
        actions.append(LogInfo(msg=(
            'WARNING: PHOTO INITIAL ESTIMATES ONLY. All X/Y/yaw and heights require '
            'physical verification. Stationary visualization only; NOT navigation calibration.'
        )))
    parent = 'base_link'
    if status == 'lidar_run01_preview':
        parent = 'base_axle_center'
        actions.append(LogInfo(msg='WARNING: run01 did not pass calibration checks. '
                                   'Axle-height frame, stationary RViz preview only.'))
    for frame, (x, y, z), (roll, pitch, yaw) in poses:
        actions.append(Node(
            package='tf2_ros', executable='static_transform_publisher', name=f'base_to_{frame}',
            arguments=[
                '--x', x, '--y', y, '--z', z,
                '--roll', roll, '--pitch', pitch, '--yaw', yaw,
                '--frame-id', parent, '--child-frame-id', frame,
            ],
            output='screen',
        ))
    return actions


def generate_launch_description():
    default_file = Path(get_package_share_directory('fw_mid_bringup')) / 'config' / 'sensor_extrinsics.yaml'
    return LaunchDescription([
        DeclareLaunchArgument('extrinsics_file', default_value=str(default_file),
                              description='YAML mounting poses in base_link, metres/radians.'),
        DeclareLaunchArgument('allow_approximate', default_value='false', choices=['true', 'false'],
                              description='Opt in to unverified preview poses, stationary use only.'),
        OpaqueFunction(function=_publish_extrinsics),
    ])
