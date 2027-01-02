"""The vertical lidarslam.store_level gives each session, against the ground truth.

  evaluate.py IMU_DIR NAME:RUN_DIR:TRUTH[:nclt] ... > OUT.jsonl

IMU_DIR/NAME.npy from get_imu.py. The true vertical is that of the SE(3) which lays the submap
positions (optimized) on the ground truth. Needs a run long enough across in two directions.
"""
import json
from pathlib import Path
import sys

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'accuracy'))
from store_ape import umeyama  # noqa: E402

from lidarslam import store_level  # noqa: E402

Z = np.array([0., 0., 1.])
NCLT_IMU = [1., 0., 0., 0., -0.11, 0.18, 0.71]  # rko_lio_nclt.yaml
for job in sys.argv[2:]:
    name, run, truth, *kind = job.split(':')
    imu = np.load(Path(sys.argv[1]) / f'{name}.npy')
    number = np.floor((imu[:, 0] - imu[0, 0]) / (store_level.BIN_NS * 1e-9)).astype(int)
    _, number = np.unique(number, return_inverse=True)
    count = np.bincount(number)
    samples = np.stack([np.bincount(number, imu[:, c]) / count for c in (0, 4, 5, 6)], axis=1)
    transform, result = store_level.from_run(run, samples, NCLT_IMU if kind else None)
    if kind:
        gt = np.load(truth)
        stamps, positions = gt[:, 0] * 1e-6, gt[:, 1:4] * [1., -1., -1.]  # z down -> up
    else:
        gt = np.loadtxt(truth)
        stamps, positions = gt[:, 0], gt[:, 1:4]
    order = np.argsort(stamps, kind='stable')
    stamps, positions = stamps[order], positions[order]
    submaps = np.loadtxt(Path(run) / 'trajectory_optimized.tum', ndmin=2)
    submaps = submaps[(submaps[:, 0] > stamps[0]) & (submaps[:, 0] < stamps[-1])]
    target = np.stack([np.interp(submaps[:, 0], stamps, positions[:, c]) for c in range(3)], axis=1)
    rotation, translation = umeyama(submaps[:, 1:4], target)
    up = rotation.T @ Z
    fit = float(np.sqrt(np.mean(np.sum((submaps[:, 1:4] @ rotation.T + translation - target) ** 2, 1))))
    after = up if transform is None else transform[:3, :3] @ up
    spread = np.sqrt(np.linalg.eigvalsh(np.cov(target.T)))[1:]
    print(json.dumps({'session': name, 'seconds': round(float(submaps[-1, 0] - submaps[0, 0])),
                      'spread_m': np.round(spread, 1).tolist(), 'fit_rmse_m': round(fit, 3),
                      'tilt_before_deg': round(store_level.angle_deg(up, Z), 3),
                      'tilt_after_deg': round(store_level.angle_deg(after, Z), 3), **result}), flush=True)
