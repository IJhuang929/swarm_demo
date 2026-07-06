#!/usr/bin/env python3
"""Extract /vrpn_mocap/MAV1/pose (or /pose_reliable) from a recorded ros2 bag
into the t,x,y,z CSV format stage0_replay_test.cpp expects.

Usage:
  python3 bag_to_csv.py <bag_dir> [--topic /vrpn_mocap/MAV1/pose_reliable] > leader.csv

Requires: rosbag2_py (comes with the ROS2 Humble desktop/base install), run
this on the ground station or dev machine that has ROS2 sourced -- not
inside the plain `dev` Docker image unless you also install ros2bag there.
"""
import argparse
import sys

from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
import rosbag2_py


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('bag_dir')
    parser.add_argument('--topic', default='/vrpn_mocap/MAV1/pose_reliable')
    args = parser.parse_args()

    reader = rosbag2_py.SequentialReader()
    storage_options = rosbag2_py.StorageOptions(uri=args.bag_dir, storage_id='sqlite3')
    converter_options = rosbag2_py.ConverterOptions('', '')
    reader.open(storage_options, converter_options)

    topic_types = reader.get_all_topics_and_types()
    type_map = {t.name: t.type for t in topic_types}
    if args.topic not in type_map:
        print(f"Topic {args.topic} not found in bag. Available topics:", file=sys.stderr)
        for t in topic_types:
            print(f"  {t.name} ({t.type})", file=sys.stderr)
        sys.exit(1)

    msg_type = get_message(type_map[args.topic])

    t0 = None
    print("# t,leader_x,leader_y,leader_z")
    while reader.has_next():
        topic, data, t_ns = reader.read_next()
        if topic != args.topic:
            continue
        msg = deserialize_message(data, msg_type)
        if t0 is None:
            t0 = t_ns
        t_sec = (t_ns - t0) / 1e9
        p = msg.pose.position
        print(f"{t_sec:.6f},{p.x:.6f},{p.y:.6f},{p.z:.6f}")


if __name__ == '__main__':
    main()
