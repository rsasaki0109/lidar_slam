#!/usr/bin/env python3
# Copyright 2026 Sasaki
# All rights reserved.
#
# Software License Agreement (BSD 2-Clause Simplified License)
#
# Redistribution and use in source and binary forms, with or without
# modification, are permitted provided that the following conditions
# are met:
#
#  * Redistributions of source code must retain the above copyright
#    notice, this list of conditions and the following disclaimer.
#  * Redistributions in binary form must reproduce the above
#    copyright notice, this list of conditions and the following
#    disclaimer in the documentation and/or other materials provided
#    with the distribution.
#
# THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
# "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
# LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
# FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
# COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
# INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
# BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
# LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
# CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
# LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
# ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
# POSSIBILITY OF SUCH DAMAGE.

r"""Synthetic bag for the odometry health gate: a loop whose odometry jumps once.

``generate`` writes a rosbag2 (MCAP) with the backend's two inputs,
``/rko_lio/odometry`` and ``/rko_lio/frame`` (base frame), a 100 Hz ``/imu``
(true gyro plus noise, for ``odometry_health_gate_use_imu``), plus the ground
truth as ``gt.tum`` next to the bag. A robot drives a rounded 20 x 12 m
rectangle through a room with boxes, then 12 m past its start so the backend
can close the loop. Scans come from the true pose. From ``--jump-time`` on,
the odometry is a fixed transform (a registration failure the frontend never
undoes) times the truth. ``--ramp-sec`` builds the transform up over that
time and ``--pivot robot`` turns it about the robot, so a pure heading
failure keeps the position continuous (only the gyro check sees it).

``score`` prints the position RMSE / max error of TUM trajectories (e.g. the
offline runner's ``trajectory_optimized.tum``) against ``gt.tum``, matching
by stamp.

Reproduce the docs/failure-detection.md comparison::

    python3 scripts/generate_odometry_jump_bag.py generate /tmp/jump/bag
    for gate in false true; do
      ros2 run graph_based_slam graph_slam_offline_runner --ros-args \
        --params-file ros/graph_based_slam/param/graphbasedslam.yaml \
        -p bag_path:=/tmp/jump/bag -p output_dir:=/tmp/jump/gate_$gate \
        -p registration_method:=NDT -p ndt_resolution:=1.0 \
        -p odometry_health_gate_enable:=$gate
    done
    python3 scripts/generate_odometry_jump_bag.py score /tmp/jump/gt.tum \
      /tmp/jump/gate_false/trajectory_optimized.tum \
      /tmp/jump/gate_true/trajectory_optimized.tum

The rotation-only case: generate with ``--jump-time 30 --jump-x 0 --jump-y 0
--jump-yaw 0.4 --ramp-sec 0.5 --pivot robot`` and run with
``-p odometry_health_gate_enable:=true -p odometry_health_gate_use_imu:=true``.
"""

from __future__ import annotations

import argparse
import math
import shutil
import sys
from pathlib import Path

import numpy as np

RATE_HZ = 10.0
SPEED_MPS = 1.5
SCAN_RANGE_M = 25.0
SCAN_POINTS = 6000
STAMP_OFFSET_SEC = 100.0
IMU_PER_SCAN = 10


def _surface(rng, a, b, c, count):
    """Return random points on the parallelogram a + s (b - a) + t (c - a)."""
    s = rng.random((count, 1))
    t = rng.random((count, 1))
    return a + s * (b - a) + t * (c - a)


def environment(rng):
    """Return a walled 36 m room with a floor and boxes away from the driving ring."""
    parts = []
    low, high, height = -18.0, 18.0, 4.0
    corners = [(low, low), (high, low), (high, high), (low, high)]
    for k in range(4):
        x0, y0 = corners[k]
        x1, y1 = corners[(k + 1) % 4]
        parts.append(_surface(
            rng, np.array([x0, y0, 0.0]), np.array([x1, y1, 0.0]),
            np.array([x0, y0, height]), 12000))
    parts.append(_surface(
        rng, np.array([low, low, 0.0]), np.array([high, low, 0.0]),
        np.array([low, high, 0.0]), 15000))
    for _ in range(40):
        cx, cy = rng.uniform(-16.0, 16.0, 2)
        on_ring = -13 < cx < 13 and -9 < cy < 9 and not (-7 < cx < 7 and -3 < cy < 3)
        if on_ring:
            continue
        half_w, half_d, box_h = rng.uniform(0.3, 2.5, 3)
        box_h += 0.5
        edges = [
            (cx - half_w, cy - half_d, cx + half_w, cy - half_d),
            (cx + half_w, cy - half_d, cx + half_w, cy + half_d),
            (cx + half_w, cy + half_d, cx - half_w, cy + half_d),
            (cx - half_w, cy + half_d, cx - half_w, cy - half_d),
        ]
        for x0, y0, x1, y1 in edges:
            parts.append(_surface(
                rng, np.array([x0, y0, 0.0]), np.array([x1, y1, 0.0]),
                np.array([x0, y0, box_h]), 400))
    return np.vstack(parts)


def trajectory():
    """Return (t, x, y, yaw) on a rounded 20 x 12 m rectangle, 12 m past the start."""
    half_x, half_y, radius = 10.0, 6.0, 2.0
    arc_centres = [
        (half_x - radius, -half_y + radius, -math.pi / 2),
        (half_x - radius, half_y - radius, 0.0),
        (-half_x + radius, half_y - radius, math.pi / 2),
        (-half_x + radius, -half_y + radius, math.pi),
    ]
    points = []
    for cx, cy, start in arc_centres:
        for k in range(50):
            angle = start + (math.pi / 2) * k / 49
            points.append((cx + radius * math.cos(angle), cy + radius * math.sin(angle)))
    points.append(points[0])
    points = np.array(points)
    lengths = np.linalg.norm(np.diff(points, axis=0), axis=1)
    cumulative = np.concatenate([[0.0], np.cumsum(lengths)])
    perimeter = cumulative[-1]
    count = int((perimeter + 12.0) / SPEED_MPS * RATE_HZ)
    poses = []
    for i in range(count):
        s = (i / RATE_HZ * SPEED_MPS) % perimeter
        j = min(int(np.searchsorted(cumulative, s, side='right')) - 1, len(lengths) - 1)
        position = points[j] + (s - cumulative[j]) / lengths[j] * (points[j + 1] - points[j])
        direction = points[j + 1] - points[j]
        poses.append((i / RATE_HZ, position[0], position[1],
                      math.atan2(direction[1], direction[0])))
    return poses


def _set_stamp(header, t):
    stamp = STAMP_OFFSET_SEC + t
    header.stamp.sec = int(stamp)
    header.stamp.nanosec = int(round((stamp - int(stamp)) * 1e9))


def generate(args):
    """Write the bag and gt.tum."""
    from nav_msgs.msg import Odometry
    from rclpy.serialization import serialize_message
    import rosbag2_py
    from sensor_msgs.msg import Imu, PointCloud2, PointField

    rng = np.random.default_rng(args.seed)
    imu_rng = np.random.default_rng(args.seed + 1)  # keeps the scans of older bags unchanged
    bag = Path(args.bag)
    if bag.exists():
        shutil.rmtree(bag)
    bag.parent.mkdir(parents=True, exist_ok=True)
    env = environment(rng)
    writer = rosbag2_py.SequentialWriter()
    writer.open(rosbag2_py.StorageOptions(uri=str(bag), storage_id='mcap'),
                rosbag2_py.ConverterOptions('cdr', 'cdr'))
    for name, msg_type in [('/rko_lio/odometry', 'nav_msgs/msg/Odometry'),
                           ('/rko_lio/frame', 'sensor_msgs/msg/PointCloud2'),
                           ('/imu', 'sensor_msgs/msg/Imu')]:
        writer.create_topic(rosbag2_py.TopicMetadata(
            id=0, name=name, type=msg_type, serialization_format='cdr'))
    poses = trajectory()
    pivot = np.zeros(2)
    if args.pivot == 'robot':
        pivot = np.array(min(poses, key=lambda p: abs(p[0] - args.jump_time))[1:3])
    previous_yaw = None
    with open(bag.parent / 'gt.tum', 'w', encoding='utf-8') as gt:
        for t, x, y, yaw in poses:
            if previous_yaw is not None:
                # 100 Hz gyro / accelerometer in base_link for the stretch that ends at t.
                rate = math.remainder(yaw - previous_yaw, 2 * math.pi) * RATE_HZ
                for k in range(1, IMU_PER_SCAN + 1):
                    imu = Imu()
                    imu_t = t - (IMU_PER_SCAN - k) / (RATE_HZ * IMU_PER_SCAN)
                    _set_stamp(imu.header, imu_t)
                    imu.header.frame_id = 'base_link'
                    imu.orientation_covariance[0] = -1.0
                    gyro_noise = imu_rng.normal(0.0, 0.002, 3)
                    imu.angular_velocity.x = gyro_noise[0]
                    imu.angular_velocity.y = gyro_noise[1]
                    imu.angular_velocity.z = rate + gyro_noise[2]
                    accel_noise = imu_rng.normal(0.0, 0.02, 3)
                    imu.linear_acceleration.x = accel_noise[0]
                    imu.linear_acceleration.y = accel_noise[1]
                    imu.linear_acceleration.z = 9.81 + accel_noise[2]
                    writer.write('/imu', serialize_message(imu),
                                 int(round((STAMP_OFFSET_SEC + imu_t) * 1e9)))
            previous_yaw = yaw
            relative = env[:, :2] - np.array([x, y])
            c, s = math.cos(-yaw), math.sin(-yaw)
            local = np.column_stack([
                c * relative[:, 0] - s * relative[:, 1],
                s * relative[:, 0] + c * relative[:, 1],
                env[:, 2] - 0.5])
            local = local[np.linalg.norm(local, axis=1) < SCAN_RANGE_M]
            local = local[rng.choice(len(local), min(SCAN_POINTS, len(local)), replace=False)]
            local += rng.normal(0.0, 0.01, local.shape)
            cloud = PointCloud2()
            _set_stamp(cloud.header, t)
            cloud.header.frame_id = 'base_link'
            cloud.height = 1
            cloud.width = len(local)
            cloud.fields = [
                PointField(name=n, offset=4 * k, datatype=PointField.FLOAT32, count=1)
                for k, n in enumerate('xyz')]
            cloud.point_step = 12
            cloud.row_step = 12 * len(local)
            cloud.data = local.astype(np.float32).tobytes()

            odom_x, odom_y, odom_yaw = x, y, yaw
            if t >= args.jump_time:
                # The failure transform, reached in full after --ramp-sec.
                share = 1.0
                if args.ramp_sec > 0:
                    share = min(1.0, (t - args.jump_time) / args.ramp_sec)
                jump_cos = math.cos(share * args.jump_yaw)
                jump_sin = math.sin(share * args.jump_yaw)
                dx, dy = x - pivot[0], y - pivot[1]
                odom_x = jump_cos * dx - jump_sin * dy + pivot[0] + share * args.jump_x
                odom_y = jump_sin * dx + jump_cos * dy + pivot[1] + share * args.jump_y
                odom_yaw = yaw + share * args.jump_yaw
            odom = Odometry()
            _set_stamp(odom.header, t)
            odom.header.frame_id = 'odom'
            odom.child_frame_id = 'base_link'
            odom.pose.pose.position.x = odom_x
            odom.pose.pose.position.y = odom_y
            odom.pose.pose.orientation.z = math.sin(odom_yaw / 2)
            odom.pose.pose.orientation.w = math.cos(odom_yaw / 2)
            stamp_ns = int(round((STAMP_OFFSET_SEC + t) * 1e9))
            writer.write('/rko_lio/odometry', serialize_message(odom), stamp_ns)
            writer.write('/rko_lio/frame', serialize_message(cloud), stamp_ns)
            gt.write(f'{STAMP_OFFSET_SEC + t:.9f} {x:.6f} {y:.6f} 0 0 0 '
                     f'{math.sin(yaw / 2):.9f} {math.cos(yaw / 2):.9f}\n')
    del writer
    print(f'wrote {bag} and {bag.parent / "gt.tum"}')
    return 0


def _read_tum(path):
    rows = {}
    for line in Path(path).read_text(encoding='utf-8').splitlines():
        values = line.split()
        if values and not values[0].startswith('#'):
            rows[round(float(values[0]), 3)] = np.array([float(values[1]), float(values[2])])
    return rows


def score(args):
    """Print the planar position error of each trajectory against gt.tum."""
    truth = _read_tum(args.gt)
    for path in args.trajectories:
        estimate = _read_tum(path)
        errors = np.array([
            np.linalg.norm(position - truth[stamp])
            for stamp, position in sorted(estimate.items()) if stamp in truth])
        if errors.size == 0:
            print(f'{path}: no stamp matches the ground truth')
            continue
        print(f'{path}: poses={errors.size} rmse={math.sqrt(float(np.mean(errors ** 2))):.3f} m '
              f'max={float(errors.max()):.3f} m')
    return 0


def main(argv=None):
    """Parse arguments and run a subcommand."""
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    sub = parser.add_subparsers(dest='command', required=True)
    gen = sub.add_parser('generate', help='write the bag and gt.tum')
    gen.add_argument('bag', help='output bag directory (gt.tum goes next to it)')
    gen.add_argument('--jump-time', type=float, default=20.0,
                     help='seconds after the start when the odometry jumps (default 20)')
    gen.add_argument('--jump-x', type=float, default=2.0)
    gen.add_argument('--jump-y', type=float, default=1.5)
    gen.add_argument('--jump-yaw', type=float, default=0.25, help='radians (default 0.25)')
    gen.add_argument('--ramp-sec', type=float, default=0.0,
                     help='seconds over which the failure builds up (default 0: one step)')
    gen.add_argument('--pivot', choices=['origin', 'robot'], default='origin',
                     help='rotate the odometry about the odom origin (a position jump too) or '
                          'about the robot at --jump-time (heading only; default origin)')
    gen.add_argument('--seed', type=int, default=7)
    gen.set_defaults(func=generate)
    sco = sub.add_parser('score', help='position error of TUM trajectories')
    sco.add_argument('gt')
    sco.add_argument('trajectories', nargs='+')
    sco.set_defaults(func=score)
    args = parser.parse_args(argv)
    return args.func(args)


if __name__ == '__main__':
    sys.exit(main())
