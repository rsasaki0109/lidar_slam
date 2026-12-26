"""Choose NCLT stretches that drive beside the base path, not on it, from ground-truth positions only
(roadmap, "Ground comparisons that see little of the stored ground").

  other_street_windows.py GT_DIR OUT.json BASE_DAY DAY ...

GT_DIR/<day>.npy: utime, x, y, z, ... The base is the first 900 s of BASE_DAY; for each other day, of
the 300 s windows with at least 60 % of their 1 Hz positions within 25 m of the base path, the one
with the smallest share within 1.5 m (the first such window on a tie).
"""
import json
import sys

import numpy as np
from scipy.spatial import cKDTree


def positions(path):
    gt = np.load(path)
    t = np.arange(gt[0, 0], gt[-1, 0], 1e6)
    return t, np.stack([np.interp(t, gt[:, 0], gt[:, c]) for c in (1, 2)], 1)


def main(gt_dir, out, base_day, *days):
    t, xy = positions(f'{gt_dir}/{base_day}.npy')
    base = t <= t[0] + 900e6
    dense = np.concatenate([np.linspace(a, b, 5) for a, b in zip(xy[base][:-1], xy[base][1:])])
    tree = cKDTree(dense)
    windows = {base_day: {'utime': [int(t[0]), int(t[base][-1])], 'base': True}}
    for day in days:
        t, xy = positions(f'{gt_dir}/{day}.npy')
        distance = tree.query(xy)[0]
        best = None
        for start in range(0, len(t) - 300, 10):
            d = distance[start:start + 300]
            near, on = float(np.mean(d < 25)), float(np.mean(d < 1.5))
            if near >= .6 and (best is None or on < best[0]):
                best = (on, near, start)
        windows[day] = None if best is None else {
            'utime': [int(t[best[2]]), int(t[best[2]] + 300e6)], 'on_path': round(best[0], 3),
            'beside': round(best[1], 3)}
    with open(out, 'w') as handle:
        json.dump(windows, handle, indent=1)
        handle.write('\n')
    print(json.dumps(windows, indent=1))


if __name__ == '__main__':
    main(*sys.argv[1:])
