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

r"""Find a spinning LiDAR's elevation offset from a drive that returns to places it has been.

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

``--trajectory OFFSET=TUM`` (twice) takes finished runs instead of a log. The exit code is 0 with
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


def zero_crossing(offsets, values):
    """Offset where the line through two (offset, climb) points is zero, and its slope."""
    slope = (values[1] - values[0]) / (offsets[1] - offsets[0])
    if abs(slope) < MIN_SENSITIVITY:
        raise CannotCalibrate(
            f'the climb changes by only {slope:.5f} m/m per degree of offset: the course has no '
            'ground in view, or the odometry does not read lidar_elevation_offset_deg')
    return offsets[0] - values[0] / slope, slope


def calibrate(trajectories, radius, min_travel, min_revisits):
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
        'lidar_elevation_offset_deg': round(float(estimate), 3),
        'range_deg': [round(float(min(quarters)), 3), round(float(max(quarters)), 3)]
        if quarters else None,
        'sensitivity_per_deg': round(float(slope), 5),
        'probes': [{'offset_deg': o, 'climb_m_per_m': round(float(np.median(r)), 5),
                    'revisits': len(r)} for o, r in zip(offsets, runs)],
    }


def run_odometry(log, params_path, offset, out):
    """Run the odometry at one offset; returns its positions and writes ``out`` (TUM)."""
    from lidarslam.odometry import drive, load_parameters
    params = load_parameters(params_path)
    params['lidar_elevation_offset_deg'] = offset
    params.setdefault('base_frame', 'base_link')
    rows = []
    drive(log, params, lambda output, _: rows.append(
        [output['time_ns'] * 1e-9, *map(float, output['pose'][:7])]))
    if not rows:
        raise RuntimeError(f'no odometry from {log}')
    np.savetxt(out, np.array(rows), fmt='%.9f')
    return np.array(rows)[:, 1:4]


def summary(report):
    """Lines to print for a report."""
    lines = [f"offset {p['offset_deg']:g} deg: climb {1000 * p['climb_m_per_m']:+.1f} m/km over "
             f"{p['revisits']} revisits" for p in report['probes']]
    low, high = report['range_deg'] or (float('nan'), float('nan'))
    lines.append(f"lidar_elevation_offset_deg: {report['lidar_elevation_offset_deg']:.2f}   "
                 f'(quarters of the revisits: {low:.2f} to {high:.2f})')
    if report['range_deg'] and low <= 0.0 <= high:
        lines.append('The range contains 0: this drive does not show that an offset is needed.')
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
    parser.add_argument('--probe', type=float, nargs=2, default=[0.0, 0.7], metavar='DEG',
                        help='the two offsets to run (default 0 0.7)')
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
    if args.probe[0] == args.probe[1]:
        parser.error('--probe needs two different offsets')
    args.out.mkdir(parents=True, exist_ok=True)

    if args.trajectory:
        runs = {}
        for item in args.trajectory:
            offset, _, path = item.partition('=')
            runs[float(offset)] = np.loadtxt(path)[:, 1:4]
    else:
        with ProcessPoolExecutor(2, multiprocessing.get_context('spawn')) as pool:
            jobs = {o: pool.submit(run_odometry, args.log, args.params, o,
                                   args.out / f'offset_{o:g}.tum') for o in args.probe}
            runs = {o: job.result() for o, job in jobs.items()}
    try:
        report = calibrate(runs, args.radius, args.min_travel, args.min_revisits)
    except CannotCalibrate as error:
        print(f'cannot calibrate: {error}', file=sys.stderr)
        return 2
    if not args.trajectory and not args.no_verify:
        offset = report['lidar_elevation_offset_deg']
        left = climbs(run_odometry(args.log, args.params, offset,
                                   args.out / f'offset_{offset:g}.tum'),
                      args.radius, args.min_travel)
        report['verify'] = {'climb_m_per_m': round(float(np.median(left)), 5),
                            'revisits': len(left)}
    (args.out / 'report.json').write_text(json.dumps(report, indent=2) + '\n', encoding='utf-8')
    print('\n'.join(summary(report)))
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
