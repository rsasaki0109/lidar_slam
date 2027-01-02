"""What `store repair` does to sessions as they are, against the NCLT ground truth.

  repair_truth.py STORE BENCH RUNS_PREFIX DAYS K WORK_DIR    (DAYS: comma-separated, one per session)

Session K is repaired in a store of the sessions 0..K (hard links); prints its horizontal RMSE before and after,
with the store laid on the ground truth by all its sessions as they were.
"""
import json
from pathlib import Path
import shutil
import sys

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE.parents[1] / 'oxford'), str(HERE.parent / 'accuracy')]
from second_site_repair import cut_store, placed  # noqa: E402
from store_ape import collect, umeyama  # noqa: E402

from lidarslam import session_repair  # noqa: E402
from lidarslam.store import Store  # noqa: E402

path, bench, runs, days, k, work = sys.argv[1:]
k, days, store = int(k), days.split(','), Store.open(path)
data = list(collect(store, Path(bench), days=days,
                    runs={e['id']: runs + day for e, day in zip(store.sessions, days)}).values())
rotation, translation = umeyama(np.concatenate([v['store'] for v in data]), np.concatenate([v['truth'] for v in data]))
cut = cut_store(path, k, None, work)
before = placed(cut)[-1]
result = session_repair.repair(cut)
after = placed(Store.open(work))[-1]
shutil.rmtree(work)


def rmse(poses):
    error = poses[data[k]['index'], :3, 3] @ rotation.T + translation - data[k]['truth']
    return round(float(np.sqrt(np.mean(np.sum(error[:, :2] ** 2, axis=1)))), 3)


print(json.dumps({'store': path, 'k': k, 'day': days[k], 'rmse_m': [rmse(before), rmse(after)], 'repair': result}))
