#!/usr/bin/env python3
"""Audit required sensor messages in uncompressed ROS 2 sqlite bags (read-only)."""
import argparse
import json
from pathlib import Path
import sqlite3


LIDAR = ('/cx/lslidar_point_cloud', 'sensor_msgs/msg/PointCloud2')
IMU = ('/imu/data_raw', 'sensor_msgs/msg/Imu')
RGB = ('/camera/color/image_raw', 'sensor_msgs/msg/Image')
INFO = ('/camera/color/camera_info', 'sensor_msgs/msg/CameraInfo')
PROFILES = {'imu': (LIDAR, IMU), 'astra': (LIDAR, RGB, INFO)}


def audit(bag, required):
    files = sorted(bag.glob('*.db3')) if bag.is_dir() else []
    if not files:
        raise ValueError(f'{bag}: no sqlite3 .db3 files found')
    streams = {}
    for path in files:
        with sqlite3.connect(f'{path.resolve().as_uri()}?mode=ro', uri=True) as db:
            for topic, msg_type, count, first, last in db.execute('''
                SELECT t.name, t.type, COUNT(m.id), MIN(m.timestamp), MAX(m.timestamp)
                FROM topics t LEFT JOIN messages m ON m.topic_id = t.id
                GROUP BY t.id
            '''):
                stream = streams.setdefault((topic, msg_type), [0, None, None])
                if count:
                    stream[0] += count
                    stream[1] = first if stream[1] is None else min(stream[1], first)
                    stream[2] = last if stream[2] is None else max(stream[2], last)
    missing = [(name, kind) for name, kind in required
               if not streams.get((name, kind), [0])[0]]
    overlap = None
    if not missing:
        intervals = [streams[key][1:] for key in required]
        overlap = max(0, min(i[1] for i in intervals) - max(i[0] for i in intervals)) / 1e9
    return {'bag': str(bag), 'files': [p.name for p in files],
            'topics': [{'name': n, 'type': t, 'count': c,
                        'span_sec': (e - s) / 1e9 if c else None}
                       for (n, t), (c, s, e) in sorted(streams.items())],
            'missing_required': [name for name, _ in missing],
            'record_time_overlap_sec': overlap,
            'passes': not missing and overlap > 0}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--profile', required=True, choices=PROFILES)
    parser.add_argument('--camera-info', default=INFO[0], help='Override Astra CameraInfo topic')
    parser.add_argument('bags', type=Path, nargs='+')
    args = parser.parse_args()
    required = PROFILES[args.profile]
    if args.profile == 'astra':
        required = (LIDAR, RGB, (args.camera_info, INFO[1]))
    try:
        reports = [audit(bag, required) for bag in args.bags]
    except (ValueError, OSError, sqlite3.Error) as exc:
        parser.exit(2, f'Audit error: {exc}\n')
    print(json.dumps(reports, ensure_ascii=False, indent=2))
    return 0 if all(r['passes'] for r in reports) else 1


if __name__ == '__main__':
    raise SystemExit(main())
