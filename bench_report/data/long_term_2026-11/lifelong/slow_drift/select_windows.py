"""DAY FROM_UTIME TO_UTIME of up to COUNT NCLT sessions spread over the dates, for the 150 m square
with its corner at X Y: each session's longest pass of at least SECONDS, padded by 10 s. From 1 Hz
ground-truth positions only.   select_windows.py BENCH X Y COUNT SECONDS
"""
from pathlib import Path
import sys

import numpy as np

bench, corner, count, least = Path(sys.argv[1]), np.array(sys.argv[2:4], float), int(sys.argv[4]), float(sys.argv[5])
found = []
for path in sorted((bench / 'gt1hz').glob('*.npy')):
    gt = np.load(path)
    gt = gt[np.isfinite(gt).all(axis=1)]
    t, xy = gt[:, 0] * 1e-6, gt[:, 1:3]
    at = np.flatnonzero(np.all((xy >= corner) & (xy <= corner + 150.0), axis=1))
    if not len(at):
        continue
    run = max(np.split(at, np.flatnonzero(np.diff(t[at]) > 10.0) + 1), key=lambda r: t[r[-1]] - t[r[0]])
    if t[run[-1]] - t[run[0]] >= least:
        found.append((path.stem, int((t[run[0]] - 10) * 1e6), int((t[run[-1]] + 10) * 1e6)))
for i in sorted(set(np.linspace(0, len(found) - 1, min(count, len(found))).round().astype(int).tolist())):
    print(*found[i])
