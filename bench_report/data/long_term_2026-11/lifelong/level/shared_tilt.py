"""Whether what is left after levelling is the sessions' or the ground truth's: the IMU's vertical in the ground
truth's world, per NCLT area. The same on every day means that the ground truth is tilted there.

  shared_tilt.py IMU_DIR BENCH K L F
"""
from pathlib import Path
import sys

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'accuracy'))
from store_ape import umeyama  # noqa: E402

from lidarslam import store_level  # noqa: E402

bench = Path(sys.argv[2])
for area in sys.argv[3:]:
    rows = []
    for file in sorted(Path(sys.argv[1]).glob(f'{area}_*.npy')):
        day = file.stem.split('_')[1]
        run = bench / area / f'run_{day}'
        up = store_level.estimate(np.loadtxt(run / 'odometry_tum.txt'), np.load(file)[:, [0, 4, 5, 6]],
                                  [1., 0., 0., 0., -0.11, 0.18, 0.71])['up']
        if up is None:
            continue
        raw, submaps = (np.loadtxt(run / f'trajectory_{n}.tum') for n in ('raw', 'optimized'))
        gt = np.load(bench / 'gt' / f'{day}.npy')
        t = gt[:, 0] * 1e-6
        inside = (submaps[:, 0] > t[0]) & (submaps[:, 0] < t[-1])
        truth = np.stack([np.interp(submaps[inside, 0], t, gt[:, c + 1] * (1, -1, -1)[c]) for c in range(3)], 1)
        rotation, _ = umeyama(submaps[inside, 1:4], truth)
        rows.append(np.degrees((rotation @ store_level.level(up, raw, submaps)[:3, :3].T)[:2, 2]))
    rows = np.array(rows)
    print(area, len(rows), 'sessions: mean', rows.mean(0).round(2), 'median', np.median(rows, 0).round(2),
          'standard deviation', rows.std(0).round(2), 'degrees about y and x')
