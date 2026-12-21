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

r"""Put a simulated truck into the real UrbanNav-HK LiDAR scans (bag to bag).

The truck is a box (``--length`` x ``--width`` x ``--height``, its floor 0.3 m above the
road) beside the car, placed in the LiDAR frame of each scan: it moves with the car, its
centre ``--gap`` m to the side of the car's flank, and its position along the car follows
a scripted profile (``--scenario``). Each scan is ray cast against it with the HDL-32E's
32 beams (-30.67 to +10.67 deg, 1.33 deg apart) every 0.16 deg of azimuth: the hits become
points (thinned to the bag's 0.2 m voxel, with the per-point time of real points at the same
azimuth), and real points behind the truck are removed. The IMU and every other scan are
copied unchanged. The car's LiDAR +y axis points ahead and +x to the right.

Scenarios (``offset`` is the truck centre ahead of the LiDAR, metres; ``t`` from ``--start``):

* ``alongside``: comes up from 25 m behind at 2 m/s relative, keeps pace for ``--hold`` s,
  then pulls ahead at 2 m/s.
* ``crawl``: passes the car at ``--crawl-speed`` m/s, from 20 m behind to 20 m ahead (for a
  stop).
* ``none``: no truck (the reference run over the same cut).

``--from`` / ``--to`` cut the bag to that drive time (all topics) to keep it small; start the
cut while the car stands, for RKO-LIO's initialization.

    python3 tools/readme_media/urbannav_demo/inject_truck.py ~/urbannav_dl/bag \
      /tmp/urbannav_truck/bag --start 80 --scenario alongside
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path

import numpy as np

from rosbags.rosbag2 import CompressionFormat, CompressionMode, Reader, Writer
from rosbags.typesys import Stores, get_typestore

ELEVATIONS = np.radians(np.linspace(-30.67, 10.67, 32))
AZIMUTH_STEP = np.radians(0.16)
GROUND_Z = -2.08  # road below the LiDAR in this recording
VOXEL = 0.2
CAR_HALF_WIDTH = 0.9
RELATIVE_SPEED = 2.0


def truck_offset(scenario, t, hold, crawl_speed):
    """Return the truck centre ahead of the LiDAR [m] at t s, or None while it is away."""
    if scenario == 'alongside':
        come = 25.0 / RELATIVE_SPEED
        if t < 0:
            return None
        if t < come:
            return -25.0 + RELATIVE_SPEED * t
        if t < come + hold:
            return 0.0
        offset = RELATIVE_SPEED * (t - come - hold)
        return offset if offset < 40.0 else None
    if scenario == 'none':
        return None
    if scenario == 'crawl':
        offset = -20.0 + crawl_speed * t
        return offset if t >= 0 and offset <= 20.0 else None
    raise ValueError(scenario)


def box_entry(origin_dirs, lo, hi):
    """Range at which rays from the origin (unit directions, N x 3) enter the box, inf if not."""
    with np.errstate(divide='ignore', invalid='ignore'):
        inv = 1.0 / origin_dirs
        t1 = lo * inv
        t2 = hi * inv
    tmin = np.nanmax(np.minimum(t1, t2), axis=1)
    tmax = np.nanmin(np.maximum(t1, t2), axis=1)
    hit = (tmax >= tmin) & (tmin > 0)
    return np.where(hit, tmin, np.inf)


def thin(points, size):
    """One point per voxel (the first)."""
    keys = np.floor(points[:, :3] / size).astype(np.int64)
    _, index = np.unique(keys, axis=0, return_index=True)
    return points[np.sort(index)]


def inject(points, lo, hi, intensity):
    """Return the scan with the box ray cast into it, and the number of truck points."""
    corners = np.array([[x, y] for x in (lo[0], hi[0]) for y in (lo[1], hi[1])])
    az_corners = np.arctan2(corners[:, 1], corners[:, 0])
    az = np.arange(az_corners.min(), az_corners.max() + AZIMUTH_STEP, AZIMUTH_STEP)
    el, az = np.meshgrid(ELEVATIONS, az, indexing='ij')
    dirs = np.stack([np.cos(el) * np.cos(az), np.cos(el) * np.sin(az), np.sin(el)], -1)
    dirs = dirs.reshape(-1, 3)
    rng = box_entry(dirs, lo, hi)
    hit = np.isfinite(rng)
    hits = dirs[hit] * rng[hit, None]
    # Real points behind the truck are hidden.
    real_range = np.linalg.norm(points[:, :3], axis=1)
    real_dirs = points[:, :3] / np.maximum(real_range, 1e-6)[:, None]
    behind = box_entry(real_dirs, lo, hi) < real_range - 0.05
    kept = points[~behind]
    if len(hits) == 0:
        return kept, 0
    # Per-point time of the real points at the nearest azimuth.
    real_az = np.arctan2(points[:, 1], points[:, 0])
    order = np.argsort(real_az)
    hit_az = np.arctan2(hits[:, 1], hits[:, 0])
    k = np.clip(np.searchsorted(real_az[order], hit_az), 0, len(order) - 1)
    times = points[order[k], 4]
    truck = np.column_stack([hits, np.full(len(hits), intensity), times]).astype(np.float32)
    truck = thin(truck, VOXEL)
    return np.vstack([kept, truck]), len(truck)


def main(argv=None):
    """Copy the bag with the truck in the scans of the scenario's window."""
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('bag', help='ROS 2 bag from scripts/download_urbannav_hk.py')
    parser.add_argument('out', type=Path, help='bag to write (must not exist)')
    parser.add_argument('--scenario', choices=['alongside', 'crawl', 'none'], default='alongside')
    parser.add_argument('--start', type=float, required=True,
                        help='drive time [s from the first scan] the scenario starts at')
    parser.add_argument('--from', dest='cut_from', type=float, default=0.0,
                        help='first drive time [s] to keep')
    parser.add_argument('--to', dest='cut_to', type=float, default=float('inf'),
                        help='last drive time [s] to keep')
    parser.add_argument('--hold', type=float, default=20.0, help='alongside: seconds at pace')
    parser.add_argument('--crawl-speed', type=float, default=1.5)
    parser.add_argument('--side', choices=['right', 'left'], default='right')
    parser.add_argument('--gap', type=float, default=1.5, help='car flank to truck side [m]')
    parser.add_argument('--length', type=float, default=12.0)
    parser.add_argument('--width', type=float, default=2.5)
    parser.add_argument('--height', type=float, default=3.5)
    parser.add_argument('--intensity', type=float, default=40.0)
    args = parser.parse_args(argv)

    store = get_typestore(Stores.ROS2_HUMBLE)
    sign = 1.0 if args.side == 'right' else -1.0
    near = CAR_HALF_WIDTH + args.gap
    x_lo, x_hi = sorted((sign * near, sign * (near + args.width)))
    log = []
    with Reader(args.bag) as reader:
        writer = Writer(args.out, version=8)
        writer.set_compression(CompressionMode.MESSAGE, CompressionFormat.ZSTD)
        writer.open()
        conns = {c.id: writer.add_connection(c.topic, c.msgtype, typestore=store)
                 for c in reader.connections}
        first = next(stamp for conn, stamp, _ in reader.messages()
                     if conn.topic == '/velodyne_points')
        for conn, stamp, raw in reader.messages():
            drive_t = (stamp - first) * 1e-9
            if drive_t < args.cut_from or drive_t > args.cut_to:
                continue
            if conn.topic == '/velodyne_points':
                t = (stamp - first) * 1e-9 - args.start
                offset = truck_offset(args.scenario, t, args.hold, args.crawl_speed)
                if offset is not None:
                    msg = store.deserialize_cdr(raw, conn.msgtype)
                    points = np.frombuffer(msg.data, np.float32).reshape(-1, 5)
                    lo = np.array([x_lo, offset - 0.5 * args.length, GROUND_Z + 0.3])
                    hi = np.array([x_hi, offset + 0.5 * args.length,
                                   GROUND_Z + 0.3 + args.height])
                    points, count = inject(points, lo, hi, args.intensity)
                    data = np.ascontiguousarray(points, dtype='<f4')
                    msg.width = len(data)
                    msg.row_step = msg.point_step * len(data)
                    msg.data = np.frombuffer(data.tobytes(), dtype=np.uint8)
                    raw = store.serialize_cdr(msg, conn.msgtype)
                    log.append({'stamp_ns': int(stamp), 'offset_m': round(offset, 3),
                                'truck_points': count})
            writer.write(conns[conn.id], stamp, raw)
        writer.close()
    meta = vars(args).copy()
    meta.update(bag=str(args.bag), out=str(args.out), box_x=[x_lo, x_hi], ground_z=GROUND_Z,
                scans=log)
    (args.out.parent / 'truck.json').write_text(json.dumps(meta, indent=1), encoding='utf-8')
    print(f'truck in {len(log)} scans; wrote {args.out}')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
