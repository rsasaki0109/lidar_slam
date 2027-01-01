"""live.py BENCH_DIR OUT_DIR ...: error of the pose the robot has (newest map->odom x odometry)."""
import json, sys
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation as R
b = Path(sys.argv[1])
g = np.load(b / 'gt/2012-09-28.npy')[:, :4]; g = g[np.isfinite(g).all(1)] * [1e-6, 1, 1, 1]
def fit(a, b):
    x, y = a - a.mean(0), b - b.mean(0); u, _, vt = np.linalg.svd(y.T @ x)
    return x @ (u @ np.diag([1, 1, np.linalg.det(u @ vt)]) @ vt).T - y
def rep(name, t, p):
    k = (t > g[0, 0]) & (t < g[-1, 0]); t, p = t[k], p[k]
    e = np.linalg.norm(fit(p, np.stack([np.interp(t, g[:, 0], g[:, i]) for i in (1, 2, 3)], 1)), axis=1)
    m = (t - g[0, 0]) // 60
    w = [np.sqrt((e[m == i]**2).mean()) for i in np.unique(m)]
    print(f'{name}: RMSE {np.sqrt((e**2).mean()):.2f} m, max {e.max():.2f} m, worst minute {max(w):.2f} m')
    return t, p
c = np.loadtxt(b / 'full/e_2012-09-28_B/trajectory_causal.tum'); rep('offline live', c[:, 0], c[:, 1:4])
r = {}
for o in map(Path, sys.argv[2:]):
    d = json.load((o / 'rec.json').open()); a, f, l = (np.array(d[k]) for k in ('odom', 'tf', 'loop'))
    i = np.searchsorted(f[:, 0], a[:, 0], 'right') - 1; i = i.clip(0)
    p = R.from_quat(f[i, 5:9]).apply(a[:, 2:5]) + f[i, 2:5]
    rep(o.name, a[:, 1], p); r[o.name] = p
    base = (a[:, 0] - a[:, 1]).min(); q = l[:-1]  # the last path is /map_save's
    z = q[:, 0] - q[:, 1] - base
    print(f'  {len(q)} corrections, behind median {np.median(z):.1f} 90% {np.percentile(z,90):.1f} max {z.max():.1f} s; '
          f'after the drive\'s end: {(q[:,0] > a[-1,0]).sum()}, last {q[-1,0]-a[-1,0]:.0f} s')
if len(r) == 2:
    x, y = r.values(); s = np.linalg.norm(x - y, axis=1); print(f'between the two arms: max {s.max():.1f} m, >1 m for {100*(s>1).mean():.0f}% of scans')
