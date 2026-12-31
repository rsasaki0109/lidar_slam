"""Recording 0013 with one wrong loop planted: does the search find its way back?

The scans of one query are shifted so that they fit a place on the wrong side of the odometry, and
the queries before it see nothing, so that the planted loop is the first one. See
plan_two_starts.txt in bench_report/data/low_overlap_loops_2026-12-29.

  python planted.py 0013 --at 1864 --methods street street_two --cache clouds --out planted.jsonl
"""

from __future__ import annotations

import argparse
from concurrent.futures import ProcessPoolExecutor
import json
import multiprocessing
from pathlib import Path

import numpy as np

import whole

CHUNKS = (245, 410)
WRONG_BY = 7.0      # m from the odometry, away from the right place
BLIND = 80          # submaps before the query that see nothing
SHIFTED = 3         # the query and the submaps joined to it


class Planted(whole.Clouds):
    at = first = shift = None

    def __init__(self, path, first, last):
        super().__init__(path, first, last)
        self.first = first

    def __getitem__(self, k):
        points, submap = super().__getitem__(k), self.first + k
        if self.at - BLIND <= submap <= self.at - SHIFTED:
            return points[:100]
        if self.at - SHIFTED < submap <= self.at:
            return points @ self.shift[:3, :3].T + self.shift[:3, 3]
        return points


def job(work):
    root, method, cache, at = work
    whole.prepare(root, cache)
    data = np.load(cache / f'{Path(root).name}.poses.npz')
    truth, odometry = data['truth'], data['odometry']
    # The submap seen again: the nearest one far enough back along the way.
    near = np.linalg.norm(truth[:at - 90, :3, 3] - truth[at, :3, 3], axis=1)
    seen = int(np.argmin(near))
    right = (np.linalg.inv(odometry[at]) @ odometry[seen]
             @ np.linalg.inv(truth[seen]) @ truth[at])  # the right pose, from the odometry's
    wrong = np.eye(4)
    wrong[:3, 3] = -WRONG_BY * right[:3, 3] / np.linalg.norm(right[:3, 3])
    wrong[2, 3] = right[2, 3]
    Planted.at, Planted.shift = at, np.linalg.inv(wrong) @ right
    whole.Clouds = Planted
    first = int(np.searchsorted(data['chunks'], CHUNKS[0]))
    assert (at - first + 1) % whole.STRIDE == 0, 'no loop is looked for at this submap'
    row = whole.run_whole((root, method, cache, CHUNKS, None))
    row.update(planted=at - first, off=round(float(np.linalg.norm((wrong - right)[:3, 3])), 2))
    return row


def main():
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('root')
    parser.add_argument('--at', nargs='+', type=int, default=(1864, 1884))
    parser.add_argument('--methods', nargs='+', default=['street', 'street_two'])
    parser.add_argument('--cache', type=Path, required=True)
    parser.add_argument('--out', required=True)
    args = parser.parse_args()
    work = [(args.root, m, args.cache, at) for at in args.at for m in args.methods]
    with ProcessPoolExecutor(4, multiprocessing.get_context('spawn'),
                             max_tasks_per_child=1) as pool, open(args.out, 'w') as stream:
        for row in pool.map(job, work):
            stream.write(json.dumps(row, default=float) + '\n')
            stream.flush()


if __name__ == '__main__':
    main()
