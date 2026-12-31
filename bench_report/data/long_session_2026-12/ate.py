"""Error of soak.py runs against the ground truth: ate.py GT_NPY RUN_DIR...

GT_NPY: rows of time [us], x, y, z, ... (NCLT). Each trajectory is fitted to it as a whole by a
rigid transform without scale. Prints the RMSE in 3D and across, live and finished, whole and per
20 minutes.
"""
from pathlib import Path
import sys

import numpy as np


def errors(path, truth):
    data = np.loadtxt(path)
    keep = (data[:, 0] > truth[0, 0]) & (data[:, 0] < truth[-1, 0])
    data = data[keep]
    wanted = np.stack([np.interp(data[:, 0], truth[:, 0], truth[:, i]) for i in (1, 2, 3)], 1)
    a, b = data[:, 1:4] - data[:, 1:4].mean(0), wanted - wanted.mean(0)
    u, _, vt = np.linalg.svd(b.T @ a)
    rotation = u @ np.diag([1, 1, np.linalg.det(u @ vt)]) @ vt
    return data[:, 0] - data[0, 0], a @ rotation.T - b


def main():
    truth = np.load(sys.argv[1])
    truth = truth[np.isfinite(truth).all(1)][:, :4]
    truth[:, 0] *= 1e-6
    for run in sys.argv[2:]:
        for name in ('trajectory_causal.tum', 'trajectory_optimized.tum'):
            t, e = errors(Path(run) / name, truth)
            across = np.linalg.norm(e[:, :2], axis=1)
            parts = [round(float(np.sqrt((across[(t >= a) & (t < a + 1200)] ** 2).mean())), 2)
                     for a in range(0, int(t[-1]), 1200)]
            print(f'{Path(run).name:10} {name:26} 3D {np.sqrt((e ** 2).sum(1).mean()):.3f} m  '
                  f'across {np.sqrt((across ** 2).mean()):.3f} m  worst {across.max():.2f}  '
                  f'per 20 min {parts}')


if __name__ == '__main__':
    main()
