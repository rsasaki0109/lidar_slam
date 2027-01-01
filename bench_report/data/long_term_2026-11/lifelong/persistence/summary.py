"""Medians and worst cases of every layer over the judges of a prefix_eval.py file.

  summary.py SCORES.jsonl
"""
import json
from pathlib import Path
import sys

import numpy as np

rows = [json.loads(line) for line in Path(sys.argv[1]).read_text().splitlines()]
rows = [row for row in rows if 'layers' in row]
print('judges', [row['k'] for row in rows])
for name in rows[0]['layers']:
    live = np.array([row['layers']['live']['G'] for row in rows])
    layer = [row['layers'][name] for row in rows]
    cut = 1 - np.array([v['G'] for v in layer]) / live
    kept = np.array([v['S'] for v in layer])
    size = [v['voxels'] / row['live_voxels'] for v, row in zip(layer, rows)]
    print(f'{name:17s} G cut: median {np.median(cut):.4f}, least {cut.min():.4f}, '
          f'fell for {int((cut > 0).sum())} of {len(rows)}; '
          f'S: median {np.median(kept):.4f}, least {kept.min():.4f}; '
          f'voxels {np.median(size):.3f}')
