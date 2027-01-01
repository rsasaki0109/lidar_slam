"""Loops added by hand (added_loop_edges_path) on the simulated low-overlap drives.

The person is simulated: they join the end of the drive to its nearest earlier place, with a guess
that is off by up to --shift metres in x and y, a quarter of that in height and --yaw degrees.
A second request names two places at least 10 m apart as if they were the same: it should be
refused. Everything else is as in run.py.

  python hand_added.py --families crossing backside --seeds 410-419 --out hand_added.jsonl
"""

from __future__ import annotations

import argparse
import json
import multiprocessing
import re
import sys
import tempfile
import time
from pathlib import Path

import numpy as np
import run
import sim
from scipy.spatial.transform import Rotation


def write_request(path, i, q, radius, relative):
    values = [*relative[:3, 3], *run.quaternion(relative[:3, :3])]
    path.write_text('from,to,search_radius_m,tx,ty,tz,qx,qy,qz,qw\n'
                    f'{i},{q},{radius},' + ','.join(f'{v:.9f}' for v in values) + '\n')


def guess(rng, relative, shift, yaw):
    off = np.eye(4)
    off[:3, :3] = Rotation.from_euler('z', rng.uniform(-yaw, yaw), degrees=True).as_matrix()
    off[:3, 3] = rng.uniform(-1, 1, 3) * [shift, shift, shift / 4]
    return relative @ off


def run_drive(job):
    family, seed, shift, yaw, radius = job
    drive, rng = sim.make_drive(family, seed), np.random.default_rng(seed)
    truth, last = drive.truth, len(drive.truth) - 1
    near = [i for i in range(last) if drive.travel[last] - drive.travel[i] >= run.MIN_TRAVEL]
    distance = {i: np.linalg.norm((truth[i] - truth[last])[:3, 3]) for i in near}
    first = min(near, key=distance.get)
    relative = np.linalg.inv(truth[first]) @ truth[last]
    row = {'family': family, 'seed': seed, 'submaps': last + 1, 'from': first, 'to': last}

    def solve(name, path, extra=None):
        with tempfile.TemporaryDirectory() as tmp:
            out = Path(tmp)
            overrides = dict(extra or {})
            if path is not None:
                write_request(out / 'request.csv', *path)
                overrides['added_loop_edges_path'] = str(out / 'request.csv')
            start = time.perf_counter()
            try:
                poses, edges, log = run.backend(drive, out, overrides)
            except AssertionError as error:
                verdicts = re.findall(r'refused \((\w+)\)', str(error))
                if not verdicts:
                    raise
                row[name] = {'refused': verdicts[0]}
                return
            gap = run.pose_error(np.linalg.inv(poses[first]) @ poses[last], truth, first, last)
            row[name] = {'ate': round(run.ate(poses, truth), 4), 'gap_m': round(gap[0], 4),
                         'seconds': round(time.perf_counter() - start, 2)}
            if path is not None:
                pair = tuple(sorted(path[:2]))
                measured = [t for i, q, _, t in edges if (i, q) == pair][0]
                error = run.pose_error(measured, truth, *pair)
                row[name] |= {'loop_error_m': round(error[0], 4),
                              'loop_error_deg': round(error[1], 3)}

    request = (first, last, radius, guess(rng, relative, shift, yaw))
    solve('search', None)
    solve('hand', request)
    solve('hand_joint', request, {'joint_registration': True})
    far = [i for i in near if distance[i] > 10.0]
    if far:
        wrong = int(rng.choice(far))
        solve('wrong_place', (wrong, last, radius, guess(rng, np.eye(4), shift, yaw)))
    return row


def main():
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('--families', nargs='+', default=list(sim.FAMILIES))
    parser.add_argument('--seeds', default='410-419', help='first-last')
    parser.add_argument('--shift', type=float, default=1.5)
    parser.add_argument('--yaw', type=float, default=8.0)
    parser.add_argument('--radius', type=float, default=2.0)
    parser.add_argument('--jobs', type=int, default=multiprocessing.cpu_count())
    parser.add_argument('--out', required=True)
    args = parser.parse_args()
    first, last = (int(x) for x in args.seeds.split('-'))
    work = [(f, s, args.shift, args.yaw, args.radius)
            for f in args.families for s in range(first, last + 1)]
    with multiprocessing.get_context('spawn').Pool(args.jobs, maxtasksperchild=4) as pool, \
            open(args.out, 'w') as stream:
        for row in pool.imap(run_drive, work):
            stream.write(json.dumps(row) + '\n')
            stream.flush()
            print(row['family'], row['seed'], *(
                f"{k}:{'refused' if 'refused' in row[k] else row[k]['ate']}"
                for k in ('search', 'hand', 'hand_joint', 'wrong_place') if k in row),
                file=sys.stderr, flush=True)


if __name__ == '__main__':
    main()
