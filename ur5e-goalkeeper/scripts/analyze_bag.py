#!/usr/bin/env python3
"""Summarize observed goal-plane crossings; never equate non-crossings with saves.
Run after recording: ros2 run keeperbot analyze_bag.py BAG_DIRECTORY --csv rounds.csv
Requires the ROS environment and rosbag2_py. Only the two ball topics are read.
"""
import argparse
import csv
from pathlib import Path
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

GOAL_X = 4.0
BALL_RADIUS = 0.1
INNER_HALF_WIDTH = 0.9
INNER_HEIGHT = 1.4
MIN_ROUND_DURATION = 8.5


def summarize(samples, duration):
    """Linearly interpolate the centre crossing of x=goal+radius.
    This is an observational metric, not a contact-based referee.
    """
    for before, after in zip(samples, samples[1:]):
        _, x0, y0, z0 = before
        _, x1, y1, z1 = after
        threshold = GOAL_X + BALL_RADIUS
        if x0 <= threshold < x1:
            fraction = (threshold - x0) / (x1 - x0)
            y = y0 + fraction * (y1 - y0)
            z = z0 + fraction * (z1 - z0)
            inside = abs(y) + BALL_RADIUS <= INNER_HALF_WIDTH and z + BALL_RADIUS <= INNER_HEIGHT
            return ('aperture_crossing' if inside else 'crossing_outside_aperture', y, z)
    if not samples:
        return ('no_pose_samples', '', '')
    if duration < MIN_ROUND_DURATION:
        return ('incomplete_observation', '', '')
    return ('no_crossing_observed_NOT_verified_save', '', '')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('bag', type=Path)
    parser.add_argument('--storage', default='', help='Auto-detect by default; mcap/sqlite3 if needed')
    parser.add_argument('--csv', type=Path, default=Path('rounds.csv'))
    args = parser.parse_args()
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(args.bag), storage_id=args.storage), rosbag2_py.ConverterOptions('', ''))
    types = {item.name: get_message(item.type) for item in reader.get_all_topics_and_types() if item.name in ('/ball/spawn_position', '/model/ball/pose')}
    rounds = []
    current = None
    end_time = 0.
    while reader.has_next():
        topic, data, stamp = reader.read_next()
        time = stamp * 1e-9
        end_time = max(end_time, time)
        if topic in types:
            message = deserialize_message(data, types[topic])
            if topic == '/ball/spawn_position':
                if current is not None:
                    current['end'] = time
                current = {'start': time, 'end': None, 'samples': []}
                rounds.append(current)
            elif current is not None:
                p = message.position
                current['samples'].append((time, p.x, p.y, p.z))
    with args.csv.open('w', newline='') as stream:
        writer = csv.writer(stream)
        writer.writerow(['round', 'observation_seconds', 'samples', 'result', 'crossing_y', 'crossing_z'])
        for index, record in enumerate(rounds, start=1):
            duration = (record['end'] if record['end'] is not None else end_time) - record['start']
            result, y, z = summarize(record['samples'], duration)
            writer.writerow([index, duration, len(record['samples']), result, y, z])
            print(index, result)
    print(f'Wrote {args.csv}; check Gazebo/video/contact evidence before reporting a save rate.')


if __name__ == '__main__':
    main()
