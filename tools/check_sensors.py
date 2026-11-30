#!/usr/bin/env python3
"""Read-only topic/TF acceptance check: never publishes control or starts drivers."""
import argparse
from collections import defaultdict
from datetime import datetime
import json
from pathlib import Path
import time

import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image, Imu, LaserScan, PointCloud2
from tf2_msgs.msg import TFMessage


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--seconds', type=float, default=10.0)
    parser.add_argument('--output', type=Path, help='Optional JSON summary, no images/cloud data saved.')
    parser.add_argument('--with-chassis', action='store_true', help='Also require already-running chassis feedback.')
    args = parser.parse_args()
    if not 2 <= args.seconds <= 120:
        parser.error('--seconds must be between 2 and 120')
    graph = {
        '/scan': (LaserScan, 'laser_link'),
        '/cx/lslidar_point_cloud': (PointCloud2, 'laser_link'),
        '/imu/data_raw': (Imu, 'imu_link'),
        '/camera/color/image_raw': (Image, 'camera_color_optical_frame'),
        '/camera/depth/image_raw': (Image, 'camera_depth_optical_frame'),
        '/camera/depth/points': (PointCloud2, 'camera_depth_optical_frame'),
        '/camera/depth/camera_info': (CameraInfo, 'camera_depth_optical_frame'),
    }
    if args.with_chassis:
        from nav_msgs.msg import Odometry
        from yhs_can_interfaces.msg import ChassisInfoFb
        graph['/wheel/odom'] = (Odometry, 'odom')
        graph['/chassis_info_fb'] = (ChassisInfoFb, None)
    counts = defaultdict(int)
    first, last, last_header, geometry = {}, {}, {}, {}
    parents = defaultdict(set)
    imu_sum = [0.0, 0.0, 0.0]
    imu_count = 0

    def receive(topic, msg):
        nonlocal imu_count
        now = time.monotonic()
        counts[topic] += 1
        first.setdefault(topic, now)
        last[topic] = now
        if hasattr(msg, 'header'):
            last_header[topic] = msg.header.frame_id
        if hasattr(msg, 'width'):
            geometry[topic] = {'width': msg.width, 'height': msg.height}
        if isinstance(msg, Imu):
            imu_count += 1
            for i, value in enumerate((msg.linear_acceleration.x, msg.linear_acceleration.y,
                                       msg.linear_acceleration.z)):
                imu_sum[i] += value

    def receive_tf(msg):
        for transform in msg.transforms:
            parents[transform.child_frame_id].add(transform.header.frame_id)

    rclpy.init()
    node = rclpy.create_node('fw_mid_read_only_acceptance')
    for topic, (msg_type, _) in graph.items():
        node.create_subscription(msg_type, topic, lambda msg, t=topic: receive(t, msg), qos_profile_sensor_data)
    node.create_subscription(TFMessage, '/tf', receive_tf, qos_profile_sensor_data)
    node.create_subscription(TFMessage, '/tf_static', receive_tf,
                             QoSProfile(depth=100, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    deadline = time.monotonic() + args.seconds
    try:
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.05)
    finally:
        node.destroy_node()
        rclpy.shutdown()
    errors = []
    topics = {}
    for topic, (_, expected_frame) in graph.items():
        count = counts[topic]
        elapsed = last.get(topic, 0) - first.get(topic, 0)
        topics[topic] = {
            'messages': count, 'received_hz': round((count - 1) / elapsed, 2) if elapsed > 0 else 0.0,
            'frame_id': last_header.get(topic), **geometry.get(topic, {}),
        }
        if count < 2:
            errors.append(f'{topic}: fewer than 2 messages')
        if expected_frame and last_header.get(topic) != expected_frame:
            errors.append(f'{topic}: expected frame {expected_frame}, got {last_header.get(topic)}')
    for child, owners in parents.items():
        if len(owners) > 1:
            errors.append(f'{child}: multiple TF parents {sorted(owners)}')
    for child in ('laser_link', 'imu_link', 'camera_link', 'camera_depth_optical_frame', 'camera_color_optical_frame'):
        seen = set()
        current = child
        while current != 'base_link' and current not in seen and len(parents.get(current, set())) == 1:
            seen.add(current)
            current = next(iter(parents[current]))
        if current != 'base_link':
            errors.append(f'{child}: no unique TF path to base_link')
    result = {
        'checked_at': datetime.now().astimezone().isoformat(timespec='seconds'),
        'scope': 'Static data/TF availability only; NOT extrinsic calibration or motion acceptance.',
        'duration_seconds': args.seconds,
        'topics': topics,
        'tf_parents': {child: sorted(values) for child, values in parents.items()},
        'mean_imu_acceleration_m_s2': [value / imu_count for value in imu_sum] if imu_count else None,
        'passed': not errors, 'errors': errors,
    }
    text = json.dumps(result, indent=2, ensure_ascii=False)
    if args.output:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(text + '\n')
    print(text)
    return 0 if not errors else 1


if __name__ == '__main__':
    raise SystemExit(main())
