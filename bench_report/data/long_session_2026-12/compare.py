"""Compares two soak.py runs: compare.py BEFORE_DIR AFTER_DIR"""
import filecmp
import json
from pathlib import Path
import sys

import numpy as np


def main():
    before, after = (Path(p) for p in sys.argv[1:3])
    for name in ('pointcloud_map', 'map.pcd', 'pose_graph.g2o', 'loop_edges.csv',
                 'trajectory_optimized.tum'):
        a, b = before / name, after / name
        if a.is_dir() and b.is_dir():
            files = sorted(p.name for p in a.iterdir())
            same = files == sorted(p.name for p in b.iterdir()) and \
                not any(filecmp.cmpfiles(a, b, files, shallow=False)[1:])
        else:
            same = a.exists() and b.exists() and filecmp.cmp(a, b, shallow=False)
        print(f'{name}: {"identical" if same else "DIFFERENT"}')
    x, y = (np.loadtxt(p / 'trajectory_causal.tum') for p in (before, after))
    n = min(len(x), len(y))
    print('live poses', len(x), len(y), 'same stamps', bool(np.all(x[:n, 0] == y[:n, 0])))
    off = np.linalg.norm(x[:n, 1:4] - y[:n, 1:4], axis=1)
    print('live position differs by (median, 95 %, max) m',
          [round(float(v), 4) for v in (*np.percentile(off, [50, 95]), off.max())])
    for path in (before, after):
        rows = [json.loads(line) for line in open(path / 'soak.jsonl')]
        minutes = [r for r in rows if 'data_min' in r]
        for first in range(0, len(minutes), 20):
            part = minutes[first:first + 20]
            print(path.name, f'min {part[0]["data_min"]:.0f}-{part[-1]["data_min"]:.0f}',
                  'wall ms/scan mean', round(np.mean([r['wall_ms_per_scan'] for r in part]), 1),
                  'worst minute', max(r['wall_ms_per_scan'] for r in part),
                  'longest scan', max(r['max_ms'] for r in part),
                  'MiB', part[-1]['rss_mib'])
        print(path.name, rows[-1])


if __name__ == '__main__':
    main()
