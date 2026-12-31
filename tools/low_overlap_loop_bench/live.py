"""The pose while driving, with and without live_joint_registration, on the simulated drives.

For every submap the error of the pose that was known when the robot was there
(trajectory_causal.tum), not of the map corrected afterwards. The submaps come 10 s apart, so
that a correction is always there for the next one, however busy the computer is.

  python live.py --families crossing backside --seeds 500-509 --out live.jsonl
"""

from __future__ import annotations

import argparse
import json
import multiprocessing
import re
import sys
import tempfile
from pathlib import Path

import numpy as np
import run
import sim
from scipy.spatial.transform import Rotation

FAMILIES = ['crossing', 'backside', 'retrace', 'aisles', 'aisles_long']
METHODS = {'loops': {}, 'live': {'live_joint_registration': True,
                                 'joint_registration_num_threads': 1}}


def live_poses(path):
    rows = np.loadtxt(path, ndmin=2)
    poses = np.tile(np.eye(4), (len(rows), 1, 1))
    poses[:, :3, :3], poses[:, :3, 3] = Rotation.from_quat(rows[:, 4:8]).as_matrix(), rows[:, 1:4]
    return poses


def score(poses, truth):
    """RMSE and largest error of the positions, and the last one, in the frame of the start."""
    at_start = truth[0] @ np.linalg.inv(poses[0])
    error = np.linalg.norm((at_start @ poses)[:, :3, 3] - truth[:, :3, 3], axis=1)
    return {'rmse': round(float(np.sqrt((error ** 2).mean())), 4),
            'end': round(float(error[-1]), 4), 'max': round(float(error.max()), 4)}


def run_drive(job):
    family, seed = job
    drive = sim.make_drive(family, seed)
    row = {'family': family, 'seed': seed, 'submaps': len(drive.truth),
           'odometry': score(drive.odometry, drive.truth)}
    for loops, extra in (('', {}), ('low_overlap_', {
            'low_overlap_loop_closure': True, 'loop_prune_inconsistent': True})):
        for name, overrides in METHODS.items():
            with tempfile.TemporaryDirectory() as tmp:
                _, edges, log = run.backend(
                    drive, Path(tmp),
                    {'causal_trajectory_output': True, **extra, **overrides}, period=10)
                result = score(live_poses(Path(tmp) / 'trajectory_causal.tum'), drive.truth)
            result['loops'] = len(edges)
            for line in log:
                if line.startswith('Live joint registration'):
                    result['pairs'] = int(re.search(r'(\d+) pairs', line)[1])
                    result['seconds'] = float(re.search(r'([\d.]+) s per update', line)[1])
            row[loops + name] = result
    return row


def main():
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('--families', nargs='+', default=FAMILIES)
    parser.add_argument('--seeds', default='500-509', help='first-last')
    parser.add_argument('--jobs', type=int, default=multiprocessing.cpu_count())
    parser.add_argument('--out', required=True)
    args = parser.parse_args()
    first, last = (int(x) for x in args.seeds.split('-'))
    work = [(f, s) for s in range(first, last + 1) for f in args.families]
    with multiprocessing.get_context('spawn').Pool(args.jobs, maxtasksperchild=4) as pool, \
            open(args.out, 'w') as stream:
        for row in pool.imap(run_drive, work):
            stream.write(json.dumps(row) + '\n')
            stream.flush()
            print(row['family'], row['seed'], ' '.join(
                f'{k}:{v["rmse"]:.3f}/{v["end"]:.3f}' for k, v in row.items()
                if isinstance(v, dict)), file=sys.stderr, flush=True)


if __name__ == '__main__':
    main()
