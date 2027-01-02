"""Part (e) of the check: a store of Keble 04 and 05, level and as it is, against the ground truth.

  end_to_end.py RUN_DIR GT_DIR     (RUN_DIR: {level,asis}_05.log, store_{level,asis}, ape_{level,asis}.json)
"""
import json
from pathlib import Path
import sys

import numpy as np

HERE = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(HERE / 'oxford'), str(HERE / 'lifelong' / 'accuracy')]
from spires_ape import collect, transform  # noqa: E402
from store_ape import umeyama  # noqa: E402

from lidarslam.store import Store  # noqa: E402
from lidarslam.store_level import angle_deg  # noqa: E402

Z = np.array([0., 0., 1.])
run = Path(sys.argv[1])
for name in ('level', 'asis'):
    text = (run / f'{name}_05.log').read_text()
    summary = json.JSONDecoder().raw_decode(text[text.rfind('\n{\n') + 1:])[0]
    data = collect(Store.open(run / f'store_{name}'), sys.argv[2],
                   ['2024-03-12-keble-college-04', '2024-03-12-keble-college-05'])
    rotation, translation = transform(data)
    ape = json.loads((run / f'ape_{name}.json').read_text())
    print(json.dumps({
        'store': name, 'tilt_deg': round(angle_deg(rotation.T @ Z, Z), 3),
        'tilt_each_deg': [round(angle_deg(umeyama(v['store'], v['truth'])[0].T @ Z, Z), 3) for v in data.values()],
        'vertical_rmse_m': [round(float(np.sqrt(np.mean(
            (v['store'] @ rotation.T + translation - v['truth'])[:, 2] ** 2))), 3) for v in data.values()],
        'horizontal_rmse_m': [v['horizontal_rmse_m'] for v in ape.values()],
        'anchor_s': round(summary['store_anchor_stamp_sec'] - summary['store_start_stamp_sec'], 1),
        'store_session': summary.get('store_session'), 'store_refused': summary.get('store_refused')}))
