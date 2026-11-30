#!/usr/bin/env python3
"""Save stationary, untransformed XYZ from one ROS 2 PointCloud2 topic."""
import argparse
import math
from pathlib import Path
import time

import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py.point_cloud2 import read_points


def read_xyz(message):
    # The structured reader also handles clouds with non-float fields such as ring.
    # Humble's reader assumes contiguous rows; do not silently decode padded rows.
    if message.row_step != message.width * message.point_step:
        raise ValueError('PointCloud2 has padded rows, which this capture does not support.')
    raw = read_points(message, field_names=('x', 'y', 'z'))
    xyz = np.column_stack([raw[axis] for axis in ('x', 'y', 'z')]).astype(np.float32)
    return xyz[np.isfinite(xyz).all(axis=1)]


def capture(args):
    batches, stamps = [], []
    error = None

    def receive(msg):
        nonlocal error
        try:
            if msg.header.frame_id != args.frame_id:
                raise ValueError(f'Expected raw frame {args.frame_id!r}, got {msg.header.frame_id!r}.')
            xyz = read_xyz(msg)
            if len(xyz) >= 3:
                batches.append(xyz)
                stamps.append([msg.header.stamp.sec, msg.header.stamp.nanosec])
        except (AssertionError, KeyError, ValueError) as exc:
            error = str(exc) or 'Failed to decode x/y/z fields.'

    rclpy.init(args=[])
    node = rclpy.create_node('lidar_mount_calibration_capture')
    try:
        node.create_subscription(PointCloud2, args.topic, receive, qos_profile_sensor_data)
        print(f'Waiting for {args.frames} frames of {args.topic} [{args.frame_id}]...', flush=True)
        deadline = time.monotonic() + args.timeout
        while len(batches) < args.frames and error is None and rclpy.ok():
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                break
            rclpy.spin_once(node, timeout_sec=min(0.2, remaining))
        if error is not None:
            raise ValueError(error)
        if len(batches) != args.frames:
            raise ValueError(f'Received only {len(batches)}/{args.frames} valid frames; nothing saved.')
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    xyz = np.concatenate(batches)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    with args.output.open('xb') as stream:
        np.savez_compressed(stream, xyz=xyz, frame_id=args.frame_id, topic=args.topic,
                            stamps=np.asarray(stamps, dtype=np.int64),
                            points_per_frame=np.asarray([len(b) for b in batches]))
    print(f'Saved {len(xyz)} XYZ samples from {len(batches)} frames: {args.output}')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path, help='New .npz path (never overwritten)')
    parser.add_argument('--topic', default='/cx/lslidar_point_cloud')
    parser.add_argument('--frame-id', default='laser_link')
    parser.add_argument('--frames', type=int, default=8)
    parser.add_argument('--timeout', type=float, default=20.0)
    args = parser.parse_args()
    if args.output.suffix != '.npz' or args.output.exists():
        parser.error('output must be a new .npz file')
    if not 1 <= args.frames <= 60 or not math.isfinite(args.timeout) or args.timeout <= 0:
        parser.error('frames must be 1–60 and timeout must be positive and finite')
    try:
        capture(args)
    except (ValueError, OSError) as exc:
        parser.exit(1, f'Capture failed: {exc}\n')


if __name__ == '__main__':
    main()
