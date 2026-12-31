"""Pick a 150 m square of NCLT for the holdout, from 1 Hz ground-truth positions only.

  select_area.py BENCH [X Y ...] > windows      (X Y: corners of further squares already used)

The square does not overlap those of the lifelong chain and of the Scan Context gate check. Of the
squares on a 30 m grid, the one that most sessions pass for 200 to 600 s without leaving for more
than 10 s; ties go to the longest total pass. Prints DAY FROM_UTIME TO_UTIME (the longest pass of
each session, padded by 10 s) of eight sessions spread evenly over the dates.
"""
from pathlib import Path
import sys

import numpy as np

SIZE = 150.0
USED = [(-180.0, -585.0), (-60.0, -260.0)]
USED += [(float(x), float(y)) for x, y in zip(sys.argv[2::2], sys.argv[3::2])]


def longest(t, xy, corner):
    inside = np.all((xy >= corner) & (xy <= np.add(corner, SIZE)), axis=1)
    at = np.flatnonzero(inside)
    if not len(at):
        return 0.0, 0.0
    runs = np.split(at, np.flatnonzero(np.diff(t[at]) > 10.0) + 1)
    run = max(runs, key=lambda r: t[r[-1]] - t[r[0]])
    return t[run[0]], t[run[-1]]


tracks = {}
for path in sorted((Path(sys.argv[1]) / 'gt1hz').glob('*.npy')):
    gt = np.load(path)
    gt = gt[np.isfinite(gt).all(axis=1)]
    tracks[path.stem] = gt[:, 0] * 1e-6, gt[:, 1:3]
best = None
for x in range(-780, 240, 30):
    for y in range(-900, 300, 30):
        if any(abs(x - ux) < SIZE and abs(y - uy) < SIZE for ux, uy in USED):
            continue
        spans = {day: longest(t, xy, (x, y)) for day, (t, xy) in tracks.items()}
        good = {day: s for day, s in spans.items() if 200.0 <= s[1] - s[0] <= 600.0}
        key = (len(good), sum(b - a for a, b in good.values()))
        if best is None or key > best[0]:
            best = key, (x, y), good
print('square', best[1], 'sessions', best[0], file=sys.stderr)
days = sorted(best[2])
for day in [days[i] for i in np.linspace(0, len(days) - 1, 8).round().astype(int)]:
    a, b = best[2][day]
    print(day, int((a - 10) * 1e6), int((b + 10) * 1e6))
