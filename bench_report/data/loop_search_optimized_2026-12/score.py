"""Score the rule of plan.md: score.py BENCH_DIR.

BENCH_DIR: gt/<day>.npy (NCLT: time [us], x, y, z, ...), full/e_<day>_<A|B>/ (the new drives) and
full/c_<day>_<A|B>/ (the earlier six), as soak.py writes them, with their output in
logs/<run>.txt. The live trajectory is sampled: every 10th pose.
"""
import csv
from pathlib import Path
import re
import sys

import json
import numpy as np
from scipy.spatial import cKDTree

NEW = ['2012-01-15', '2012-05-11', '2012-09-28', '2012-11-04']
OLD = ['2012-01-22', '2012-01-08', '2012-02-02', '2012-05-26', '2012-03-31', '2012-08-20']


def fit(a, b):
    """Return a, moved rigidly onto b, minus b."""
    x, y = a - a.mean(0), b - b.mean(0)
    u, _, vt = np.linalg.svd(y.T @ x)
    return x @ (u @ np.diag([1, 1, np.linalg.det(u @ vt)]) @ vt).T - y


def rms(e):
    return float(np.sqrt((e ** 2).sum(1).mean()))


def main():
    bench = Path(sys.argv[1])
    new = [d for d in NEW if (bench / f'full/e_{d}_B/trajectory_optimized.tum').exists()]
    truth = {}
    for day in OLD + new:
        g = np.load(bench / f'gt/{day}.npy')[:, :4]
        truth[day] = g[np.isfinite(g).all(1)] * [1e-6, 1, 1, 1]

    def load(day, arm, name, step=1):
        run = f'{"e" if day in NEW else "c"}_{day}_{arm}'
        data, g = np.loadtxt(bench / 'full' / run / name)[::step], truth[day]
        data = data[(data[:, 0] > g[0, 0]) & (data[:, 0] < g[-1, 0])]
        place = np.stack([np.interp(data[:, 0], g[:, 0], g[:, k]) for k in (1, 2, 3)], 1)
        return place, data[:, 1:4]

    finished = {(d, a): load(d, a, 'trajectory_optimized.tum') for d in OLD + new for a in 'AB'}
    errors = {k: fit(v[1], v[0]) for k, v in finished.items()}
    trees = {k: cKDTree(v[0][:, :2]) for k, v in finished.items()}

    def between(day, arm, place, poses):
        result, error = [], fit(poses, place)
        for other in OLD + new:
            if other != day:
                gap, near = trees[other, arm].query(place[:, :2])
                same = gap < 3
                # Both days' errors at this day's place: the two paths are up to 3 m apart.
                result.append(rms(fit(place[same] + error[same],
                                      place[same] + errors[other, arm][near[same]])))
        return float(np.median(result))

    ratios = []
    for day in OLD + new:
        values = {}
        for arm in 'AB':
            place, poses = finished[day, arm]
            live_place, live = load(day, arm, 'trajectory_causal.tum', 10)
            values[arm] = [between(day, arm, place, poses), between(day, arm, live_place, live),
                           rms(fit(poses, place)), rms(fit(live, live_place))]
            run = f'{"e" if day in NEW else "c"}_{day}_{arm}'
            raw = np.loadtxt(bench / 'full' / run / 'trajectory_raw.tum')[:, 0]
            g = truth[day]
            at = np.stack([np.interp(raw, g[:, 0], g[:, k]) for k in (1, 2, 3)], 1)
            edges = list(csv.reader((bench / 'full' / run / 'loop_edges.csv').open()))[1:]
            off = [abs(np.linalg.norm([float(x) for x in e[3:6]]) -
                       np.linalg.norm(at[int(e[0])] - at[int(e[1])])) for e in edges]
            minutes = [json.loads(line) for line in (bench / 'full' / run / 'soak.jsonl').open()]
            log = (bench / 'logs' / f'{run}.txt').read_text(errors='replace')
            lag = re.findall(r'worker at most ([\d.]+) s', log)
            print(f'{day} {arm} between days {values[arm][0]:.2f} live {values[arm][1]:.2f} | '
                  f'ground truth {values[arm][2]:.2f} live {values[arm][3]:.2f} | '
                  f'{len(edges)} loops, worst {max(off):.2f} m | worst minute '
                  f'{max(m.get("wall_ms_per_scan", 0) for m in minutes):.1f} ms, '
                  f'behind {lag[-1] if lag else "?"} s')
        a, b = values['A'], values['B']
        print(f'   B/A between days {100 * (b[0] / a[0] - 1):+.1f}% live '
              f'{100 * (b[1] / a[1] - 1):+.1f}% | ground truth {b[2] - a[2]:+.2f} m live '
              f'{b[3] - a[3]:+.2f} m' + ('' if day in NEW else '   (earlier drive, not judged)'))
        if day in NEW:
            ratios.append(b[0] / a[0])
    if ratios:
        mean = np.exp(np.mean(np.log(ratios)))
        print(f'{len(ratios)} new drives: between days B/A {100 * (mean - 1):+.1f}% (geometric)')


if __name__ == '__main__':
    main()
