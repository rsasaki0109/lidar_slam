"""Whole recordings: the annotated loops split by how much of the view they share.

The overlap is that of real.py: the share of the later view with a point of the earlier one within
0.3 m, at the annotators' poses. Per method and group: loops closed in the final trajectory, and
loops with a right edge of their own (within whole.NEAR chunks at both ends), since a loop can also
be closed by its neighbours.

  python whole_overlap.py 0002 0003 --cache clouds --results a.jsonl b.jsonl --out overlap.json
"""

from __future__ import annotations

import argparse
import json
import multiprocessing
from pathlib import Path
from types import SimpleNamespace

import numpy as np

import real
import run
import sim
import whole
from whole_summary import closed, WRONG

GROUPS = {'below 0.3': (0.0, 0.3), '0.3 to 0.5': (0.3, 0.5), '0.5 and more': (0.5, 1.01)}


def overlaps(job):
    root, cache = job
    name, folder = Path(root).name, real.session(root)
    data = np.load(cache / f'{name}.poses.npz')
    chunks, truth = data['chunks'], data['truth']
    drive = SimpleNamespace(truth=truth, scans=whole.Clouds(cache / f'{name}.npy', 0, len(chunks)))
    found = {}
    for a, b in real.read_loops(folder, real.read_poses(folder / 'session-mlc_poses.mrp')):
        if a not in chunks or b not in chunks:
            continue
        later = np.flatnonzero(chunks == b)
        middle = later[len(later) // 2]
        near = np.flatnonzero(np.abs(chunks - a) <= real.AROUND)
        nearest = near[np.argmin(np.linalg.norm(truth[near, :3, 3] - truth[middle, :3, 3], axis=1))]
        found[f'{a}-{b}'] = round(sim.true_overlap(
            drive, range(max(0, nearest - run.WINDOW), nearest + run.WINDOW + 1),
            range(middle, middle - run.WINDOW, -1)), 3)
    return name, found, chunks.tolist()


def main():
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('roots', nargs='+')
    parser.add_argument('--cache', type=Path, required=True)
    parser.add_argument('--results', nargs='+', required=True)
    parser.add_argument('--out', help='the overlap of every loop')
    args = parser.parse_args()
    with multiprocessing.Pool() as pool:
        done = pool.map(overlaps, [(r, args.cache) for r in args.roots], chunksize=1)
    overlap, chunks = {n: o for n, o, _ in done}, {n: c for n, _, c in done}
    if args.out:
        Path(args.out).write_text(json.dumps(overlap, indent=1) + '\n')
    rows = [json.loads(x) for p in args.results for x in Path(p).read_text().splitlines()]
    runs = {(r['method'], r['recording']): r for r in rows if r['recording'] in overlap}
    methods = [m for m in dict.fromkeys(m for m, _ in runs)
               if all((m, n) in runs for n in overlap)]
    print('open loops only: final trajectory closed / with a right edge of their own')
    for group, (low, high) in GROUPS.items():
        for m in methods:
            total = shut = own = 0
            for n in overlap:
                r = runs[m, n]
                right = [(chunks[n][e[0]], chunks[n][e[1]]) for e in r['edges']
                         if e[3] <= WRONG[0] and e[4] <= WRONG[1]]
                for (a, b), gap, before in zip(r['loops'], r['gaps'], runs['none', n]['gaps']):
                    if closed(before) or not low <= overlap[n][f'{a}-{b}'] < high:
                        continue
                    total += 1
                    shut += closed(gap)
                    own += any(abs(i - a) <= whole.NEAR and abs(q - b) <= whole.NEAR
                               for i, q in right)
            print(f'{group:14}{m:16}{shut:4} /{own:4} of {total}')


if __name__ == '__main__':
    main()
