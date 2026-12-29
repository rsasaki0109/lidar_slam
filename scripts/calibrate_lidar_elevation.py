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
#    copyright notice, this list of conditions and the following disclaimer
#    in the documentation and/or other materials provided with the distribution.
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
# LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY
# WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY
# OF SUCH DAMAGE.

r"""Find a LiDAR's elevation offset or its IMU's pitch from a drive that returns to its places.

Beams that read high by a fraction of a degree make flat ground a shallow cone, and the
odometry climbs in proportion to the distance driven (``docs/research/
urbannav-height-drift-2026-12.md``). RKO-LIO's ``lidar_elevation_offset_deg`` corrects it; this
tool finds the value without a ground truth:

1. Run the odometry at two offsets (``--probe``), in parallel.
2. Wherever the trajectory comes back within ``--radius`` metres horizontally of a place it left
   at least ``--min-travel`` metres earlier, take the height difference per metre driven between
   the two visits. The median over these revisits is the climb.
3. The climb is close to linear in the offset, so the line through the two probes gives the
   offset where it is zero. The same from each quarter of the revisits gives a range.
4. Unless ``--no-verify``, run once more at the result and report the climb left.

Needs a course that revisits places on the same level: a closed loop on one floor, a block driven
twice. Stacked floors or a bridge crossed over and under look like revisits and are not. Use the
odometry parameters the drive will run with; a tilting odometry frame also climbs, so turn on
``gravity_window_alignment`` and ``gravity_alignment_relevel_map`` first if it does.

    python3 scripts/calibrate_lidar_elevation.py ~/urbannav_dl/bag \
      --params ros/lidarslam/param/rko_lio_urbannav_hk.yaml --out /tmp/elevation

``--what imu-pitch`` finds, the same way, the pitch between the IMU and the LiDAR instead, for an
odometry that runs with ``gravity_alignment_subtract_motion``. That levels the IMU, so half a degree
between the two makes the odometry climb 9 m per km; the elevation offset hardly matters then. The
result is the angle to add and the ``extrinsic_imu2base_quat_xyzw_xyz`` that has it. ``--forward``
is the axis of the base frame that points ahead::

    python3 scripts/calibrate_lidar_elevation.py BAG --what imu-pitch --forward y \
      --params ros/lidarslam/param/rko_lio_urbannav_hk.yaml --out /tmp/pitch

``--trajectory=OFFSET=TUM`` (twice) takes finished runs instead of a log. The exit code is 0 with
an estimate, 2 when the drive cannot give one (no revisits, or the offset has no effect).
"""

from __future__ import annotations

import argparse
import json
import multiprocessing
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

# A climb this insensitive to the offset (m per m driven, per degree) cannot be calibrated.
# UrbanNav-HK's HDL-32E changes by 0.027.
MIN_SENSITIVITY = 0.002

ELEVATION, IMU_PITCH = 'elevation', 'imu-pitch'
RESULT = {ELEVATION: 'lidar_elevation_offset_deg', IMU_PITCH: 'imu_pitch_deg'}
PROBES = {ELEVATION: [0.0, 0.7], IMU_PITCH: [-0.5, 0.5]}
IMU_EXTRINSIC = 'extrinsic_imu2base_quat_xyzw_xyz'
SUBTRACT_MOTION = 'gravity_alignment_subtract_motion'
FORWARD = {'x': (1.0, 0.0), '-x': (-1.0, 0.0), 'y': (0.0, 1.0), '-y': (0.0, -1.0)}


class CannotCalibrate(RuntimeError):
    """The drive does not determine the offset."""


def find_revisits(positions, radius, min_travel, step=2.0):
    """(earlier, later) row indices and travel between them, of each place seen again.

    The trajectory is sampled every ``step`` metres, so a stop does not count many times. Each
    sample is paired with the horizontally nearest one at least ``min_travel`` metres before it.
    """
    travel = np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(positions, axis=0), axis=1))]
    rows = np.unique(np.searchsorted(travel, np.arange(0.0, travel[-1], step)))
    xy, along = positions[rows, :2], travel[rows]
    pairs = []
    for i in range(len(rows)):
        earlier = np.searchsorted(along, along[i] - min_travel, side='right')
        if earlier == 0:
            continue
        gaps = np.linalg.norm(xy[:earlier] - xy[i], axis=1)
        j = int(gaps.argmin())
        if gaps[j] <= radius:
            pairs.append((rows[j], rows[i], along[i] - along[j]))
    return pairs


def climbs(positions, radius, min_travel):
    """Height gained per metre driven at each revisit, in the order they are made."""
    pairs = find_revisits(positions, radius, min_travel)
    return np.array([(positions[b, 2] - positions[a, 2]) / d for a, b, d in pairs])


def pitched_extrinsic(extrinsic, degrees, forward):
    """The IMU extrinsic with the IMU turned nose-up by ``degrees`` in the base frame.

    ``extrinsic`` is a quaternion (xyzw) and a position; the axis is the base's right-hand side.
    """
    ahead = FORWARD[forward]
    half = np.radians(degrees) / 2.0
    ax, ay, az = np.sin(half) * np.array([ahead[1], -ahead[0], 0.0])
    aw = np.cos(half)
    x, y, z, w = extrinsic[:4]
    turned = np.array([aw * x + ax * w + ay * z - az * y, aw * y - ax * z + ay * w + az * x,
                       aw * z + ax * y - ay * x + az * w, aw * w - ax * x - ay * y - az * z])
    return [*map(float, turned / np.linalg.norm(turned)), *map(float, extrinsic[4:])]


def check_forward(rows, forward):
    """Refuse a ``--forward`` that is not where the vehicle goes. ``rows``: x y z qx qy qz qw."""
    xy, (qx, qy, qz, qw) = rows[:, :2], rows[:, 3:7].T
    yaw = np.arctan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz))[:-1]
    step = np.diff(xy, axis=0)
    body = np.array([np.sum(np.cos(yaw) * step[:, 0] + np.sin(yaw) * step[:, 1]),
                     np.sum(np.cos(yaw) * step[:, 1] - np.sin(yaw) * step[:, 0])])
    body /= max(np.linalg.norm(body), 1e-9)
    if body @ np.array(FORWARD[forward]) < 0.9:
        likely = max(FORWARD, key=lambda name: body @ np.array(FORWARD[name]))
        raise CannotCalibrate(f'the vehicle does not go along {forward} of the base frame: '
                              f'try --forward={likely}')


def zero_crossing(offsets, values):
    """Offset where the line through two (offset, climb) points is zero, and its slope."""
    slope = (values[1] - values[0]) / (offsets[1] - offsets[0])
    if abs(slope) < MIN_SENSITIVITY:
        raise CannotCalibrate(
            f'the climb changes by only {slope:.5f} m/m per degree of offset: the course has no '
            'ground in view, or the odometry does not read the parameter')
    return offsets[0] - values[0] / slope, slope


def calibrate(trajectories, radius, min_travel, min_revisits, what=ELEVATION):
    """Offset estimate from two runs: ``{offset_deg: N x 3 positions}``."""
    offsets = sorted(trajectories)
    if len(offsets) != 2:
        raise ValueError('two different offsets are needed')
    runs = [climbs(trajectories[o], radius, min_travel) for o in offsets]
    fewest = min(len(r) for r in runs)
    if fewest < min_revisits:
        raise CannotCalibrate(
            f'{fewest} revisits (at least {min_revisits} needed): the drive must come back within '
            f'{radius:g} m of places it left {min_travel:g} m of driving earlier')
    estimate, slope = zero_crossing(offsets, [np.median(r) for r in runs])
    quarters = []
    for parts in zip(*(np.array_split(r, 4) for r in runs)):
        try:
            quarters.append(zero_crossing(offsets, [np.median(p) for p in parts])[0])
        except CannotCalibrate:
            pass
    return {
        RESULT[what]: round(float(estimate), 3),
        'range_deg': [round(float(min(quarters)), 3), round(float(max(quarters)), 3)]
        if quarters else None,
        'sensitivity_per_deg': round(float(slope), 5),
        'probes': [{'offset_deg': o, 'climb_m_per_m': round(float(np.median(r)), 5),
                    'revisits': len(r)} for o, r in zip(offsets, runs)],
    }


def run_odometry(log, params_path, offset, out, what=ELEVATION, forward='x'):
    """Run the odometry at one offset; returns its poses (x y z quaternion), written to ``out``."""
    from lidarslam.odometry import drive, load_parameters
    params = load_parameters(params_path)
    if what == IMU_PITCH:
        params[IMU_EXTRINSIC] = pitched_extrinsic(params[IMU_EXTRINSIC], offset, forward)
    else:
        params['lidar_elevation_offset_deg'] = offset
    params.setdefault('base_frame', 'base_link')
    rows = []
    state = drive(log, params, lambda output, _: rows.append(
        [output['time_ns'] * 1e-9, *map(float, output['pose'][:7])]))
    needed = SUBTRACT_MOTION if what == IMU_PITCH else 'lidar_elevation_offset_deg'
    if needed in state['driver'].unused_parameters:
        raise RuntimeError(f'the installed lidarslam does not know {needed}: update it')
    if not rows:
        raise RuntimeError(f'no odometry from {log}')
    np.savetxt(out, np.array(rows), fmt='%.9f')
    return np.array(rows)[:, 1:8]


def summary(report, what=ELEVATION):
    """Lines to print for a report."""
    name = RESULT[what]
    lines = [f"offset {p['offset_deg']:g} deg: climb {1000 * p['climb_m_per_m']:+.1f} m/km over "
             f"{p['revisits']} revisits" for p in report['probes']]
    low, high = report['range_deg'] or (float('nan'), float('nan'))
    lines.append(f'{name}: {report[name]:.2f}   '
                 f'(quarters of the revisits: {low:.2f} to {high:.2f})')
    if report['range_deg'] and low <= 0.0 <= high:
        lines.append('The range contains 0: this drive does not show that an offset is needed.')
    if IMU_EXTRINSIC in report:
        values = ', '.join(f'{v:.7g}' for v in report[IMU_EXTRINSIC])
        lines.append(f'{IMU_EXTRINSIC}: [{values}]')
    if 'verify' in report:
        v = report['verify']
        lines.append(f"at that offset: climb {1000 * v['climb_m_per_m']:+.1f} m/km over "
                     f"{v['revisits']} revisits")
    return lines


def main(argv=None):
    """Command line."""
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('log', nargs='?', help='LiDAR + IMU log (rosbag2 directory or ROS 1 .bag)')
    parser.add_argument('--params', help='RKO-LIO parameter file the drive will run with')
    parser.add_argument('--out', type=Path, required=True,
                        help='directory for report.json and the trajectories')
    parser.add_argument('--what', choices=list(RESULT), default=ELEVATION,
                        help="the LiDAR's elevation offset (default) or the IMU's pitch")
    parser.add_argument('--forward', choices=list(FORWARD), default='x',
                        help='axis of the base frame that points ahead, for imu-pitch (default x)')
    parser.add_argument('--probe', type=float, nargs=2, metavar='DEG',
                        help='the two offsets to run (default 0 0.7, for imu-pitch -0.5 0.5)')
    parser.add_argument('--trajectory', action='append', default=[], metavar='OFFSET=TUM',
                        help='a finished run at this offset (give two; no log is read)')
    parser.add_argument('--radius', type=float, default=10.0,
                        help='horizontal distance that counts as the same place [m]')
    parser.add_argument('--min-travel', type=float, default=100.0,
                        help='driving between two visits, at least [m]')
    parser.add_argument('--min-revisits', type=int, default=20,
                        help='revisits needed (one per 2 m of repeated course)')
    parser.add_argument('--no-verify', action='store_true', help='skip the run at the result')
    args = parser.parse_args(argv)
    if not args.trajectory and not (args.log and args.params):
        parser.error('give a log and --params, or two --trajectory')
    if args.trajectory and len({t.partition('=')[0] for t in args.trajectory}) != 2:
        parser.error('--trajectory is needed twice, at two offsets')
    args.probe = args.probe or PROBES[args.what]
    if args.probe[0] == args.probe[1]:
        parser.error('--probe needs two different offsets')
    extrinsic = None
    if args.params:
        from lidarslam.odometry import load_parameters
        params = load_parameters(args.params)
        extrinsic = params.get(IMU_EXTRINSIC)
        subtracts = bool(params.get(SUBTRACT_MOTION, False))
        if args.what == IMU_PITCH and not (subtracts and extrinsic):
            parser.error(f'imu-pitch needs {SUBTRACT_MOTION}: true and {IMU_EXTRINSIC} in --params')
        if args.what == ELEVATION and subtracts:
            parser.error(f'with {SUBTRACT_MOTION} the elevation offset hardly makes the odometry '
                         'climb: turn it off in --params for this')
    args.out.mkdir(parents=True, exist_ok=True)

    if args.trajectory:
        runs = {}
        for item in args.trajectory:
            offset, _, path = item.partition('=')
            runs[float(offset)] = np.loadtxt(path)[:, 1:8]
    else:
        with ProcessPoolExecutor(2, multiprocessing.get_context('spawn')) as pool:
            jobs = {o: pool.submit(run_odometry, args.log, args.params, o,
                                   args.out / f'offset_{o:g}.tum', args.what, args.forward)
                    for o in args.probe}
            runs = {o: job.result() for o, job in jobs.items()}
    try:
        if args.what == IMU_PITCH:
            for rows in runs.values():
                check_forward(rows, args.forward)
        report = calibrate({o: rows[:, :3] for o, rows in runs.items()}, args.radius,
                           args.min_travel, args.min_revisits, args.what)
    except CannotCalibrate as error:
        print(f'cannot calibrate: {error}', file=sys.stderr)
        return 2
    offset = report[RESULT[args.what]]
    if args.what == IMU_PITCH and extrinsic:
        report[IMU_EXTRINSIC] = pitched_extrinsic(extrinsic, offset, args.forward)
    if not args.trajectory and not args.no_verify:
        rows = run_odometry(args.log, args.params, offset, args.out / f'offset_{offset:g}.tum',
                            args.what, args.forward)
        left = climbs(rows[:, :3], args.radius, args.min_travel)
        report['verify'] = {'climb_m_per_m': round(float(np.median(left)), 5),
                            'revisits': len(left)}
    (args.out / 'report.json').write_text(json.dumps(report, indent=2) + '\n', encoding='utf-8')
    print('\n'.join(summary(report, args.what)))
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
