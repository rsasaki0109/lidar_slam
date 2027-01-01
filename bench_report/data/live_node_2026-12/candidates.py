"""candidates.py BENCH_DIR: error, loops and CPU of the offline runs full/<name>, as soak.py writes them."""
import json
from pathlib import Path
import sys

import numpy as np

b = Path(sys.argv[1])
g = np.load(b / 'gt/2012-09-28.npy')[:, :4]
g = g[np.isfinite(g).all(1)] * [1e-6, 1, 1, 1]


def fit(a, b):
    x, y = a - a.mean(0), b - b.mean(0)
    u, _, vt = np.linalg.svd(y.T @ x)
    return x @ (u @ np.diag([1, 1, np.linalg.det(u @ vt)]) @ vt).T - y


for n in ('e_2012-09-28_B', 's_stride2', 's_stride3', 's_cand1'):
    d = b / 'full' / n
    out = [n]
    for f in ('trajectory_causal.tum', 'trajectory_optimized.tum'):
        c = np.loadtxt(d / f)
        c = c[(c[:, 0] > g[0, 0]) & (c[:, 0] < g[-1, 0])]
        place = np.stack([np.interp(c[:, 0], g[:, 0], g[:, i]) for i in (1, 2, 3)], 1)
        e = np.linalg.norm(fit(c[:, 1:4], place), axis=1)
        out.append(f'{f[11:-4]} {np.sqrt((e**2).mean()):.2f} max {e.max():.2f}')
    w = np.array([r['cpu_ms_per_scan'] for r in map(json.loads, (d / 'soak.jsonl').open())
                  if 'cpu_ms_per_scan' in r])
    loops = len((d / 'loop_edges.csv').read_text().splitlines()) - 1
    print(*out, f'loops {loops}', f'busiest minute {w.max():.0f} ms/scan, busiest ten {np.sort(w)[-10:].mean():.0f}',
          sep=' | ')
