#!/usr/bin/env python3
"""Turns a ROS 2 bag into a latefuse log.

    ros2 run latefuse_ros bag_to_log my_bag log.csv --odom /odom --fix /uwb/pose [--truth /mocap/pose]

A bag stores when each message ARRIVED, and header.stamp says when it was TAKEN.
So the real delay of your sensor goes into the log too.

Message types: --odom nav_msgs/Odometry; --fix and --truth Odometry, PoseStamped or
PoseWithCovarianceStamped. The arrival time of --odom is ignored.
"""
import argparse
import math
from pathlib import Path

import rosbag2_py
import yaml
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message


def pose_of(m):
    return m.pose.pose if hasattr(m.pose, "pose") else m.pose


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def convert(bag, out, odom, fix, truth=None, sigma=None, speed_noise=0.05, turn_noise=0.02):
    info = yaml.safe_load((Path(bag) / "metadata.yaml").read_text())["rosbag2_bagfile_information"]
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(bag), storage_id=info["storage_identifier"]),
                rosbag2_py.ConverterOptions("cdr", "cdr"))
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    for name in filter(None, (odom, fix, truth)):
        if name not in types:
            raise SystemExit(f"topic {name} is not in the bag. It has: {', '.join(sorted(types))}")

    inputs, fixes, truths = [], [], []
    while reader.has_next():
        topic, data, arrived = reader.read_next()
        if topic not in (odom, fix, truth):
            continue
        m = deserialize_message(data, get_message(types[topic]))
        t, arrived = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, arrived * 1e-9
        if topic == odom:
            v = m.twist.twist
            inputs.append((t, v.linear.x, v.linear.y, v.angular.z))
        if topic == fix:
            p, c = pose_of(m), getattr(m.pose, "covariance", None)
            sx, sy = (sigma, sigma) if sigma else (math.sqrt(c[0]), math.sqrt(c[7])) if c is not None else (0, 0)
            if sx <= 0 or sy <= 0:
                raise SystemExit("the position readings have no covariance: use --sigma")
            fixes.append((t, max(arrived, t), p.position.x, p.position.y, sx, sy, yaw_of(p.orientation)))
        if topic == truth:
            p = pose_of(m)
            truths.append((t, p.position.x, p.position.y))
    if len(inputs) < 2 or not fixes:
        raise SystemExit("the bag has no odometry or no position readings")

    inputs.sort()
    first = min(fixes, key=lambda f: f[1])
    t0, gaps = first[0], sorted(b[0] - a[0] for a, b in zip(inputs, inputs[1:]))
    with open(out, "w") as f:
        f.write(f"# from {Path(bag).name}: odom {odom}, fix {fix}, truth {truth}\n")
        f.write(f"noise,{speed_noise},{turn_noise},{max(gaps[len(gaps) // 2], 1e-4)},1e-10\n")
        f.write(f"init,0,{first[2]},{first[3]},{first[6]},{max(first[4], first[5])},0.3,0.01\n")
        for t, *v in inputs:
            if t >= t0:
                f.write(f"input,{t - t0:.6f},{','.join(map(repr, v))}\n")
        for t, arrived, *v, _ in fixes:
            if t >= t0:
                f.write(f"xy,{t - t0:.6f},{arrived - t0:.6f},{','.join(map(repr, v))}\n")
        for t, x, y in truths:
            if t >= t0:
                f.write(f"truth,{t - t0:.6f},{x!r},{y!r}\n")
    delays = sorted(b - a for a, b, *_ in fixes)
    print(f"{len(inputs)} odometry, {len(fixes)} position, {len(truths)} truth messages")
    print(f"delay of the position readings: middle {delays[len(delays) // 2]:.3f} s, longest {delays[-1]:.3f} s")


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("bag")
    ap.add_argument("out")
    ap.add_argument("--odom", required=True)
    ap.add_argument("--fix", required=True)
    ap.add_argument("--truth")
    ap.add_argument("--sigma", type=float, help="size of the position noise in metres")
    ap.add_argument("--speed-noise", type=float, default=0.05)
    ap.add_argument("--turn-noise", type=float, default=0.02)
    a = ap.parse_args()
    convert(a.bag, a.out, a.odom, a.fix, a.truth, a.sigma, a.speed_noise, a.turn_noise)
