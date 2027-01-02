"""The rule of `store assess` for a session off across, before and after the change, on the results of
measure.py (roadmap "Calling off a session that drifted slowly").   rules.py RESULTS.jsonl ...
"""
import json
from pathlib import Path
import sys

import numpy as np

SHARE, FAR_M, DRIFT_M, RATIO = 0.3, 1.0, 0.5, 2.5


def lengths(cells):
    return np.array([length for length, points in cells if points >= 200])


def spread(row):
    found = [np.quantile(lengths(c), 1 - SHARE) for c in row['earlier'].values() if len(lengths(c))]
    return float(np.median(found)) if found else 0.0


def off(row, limit):
    found = lengths(row['cells'])
    return bool(len(found)) and bool(np.sum(found > limit) >= SHARE * len(found))


def called(row):
    """(before the change, after it)"""
    before = off(row, FAR_M)
    return before, before or off(row, max(DRIFT_M, RATIO * spread(row)))


if __name__ == '__main__':
    rows = [json.loads(line) for path in sys.argv[1:] for line in Path(path).read_text().splitlines()]
    rows = [row for row in rows if row['error_m']]
    for variant in dict.fromkeys(row['variant'] for row in rows):
        group = [row for row in rows if row['variant'] == variant]
        calls = np.array([called(row) for row in group])
        print(f'{variant:9s} {len(group)} sessions, RMSE of the displacement '
              f'{np.median([r["error_m"][0] for r in group]):.2f} m (median); called off {calls[:, 0].sum()} -> '
              f'{calls[:, 1].sum()}')
        if variant in ('natural', 'drift3'):
            names = [f"{r['store']}:{r['k']}" for r in group]
            print('   only after:', *[n for n, c in zip(names, calls) if c[1] and not c[0]])
            print('   called off in both:' if variant == 'natural' else '   never:',
                  *[n for n, c in zip(names, calls) if (c[0] if variant == 'natural' else not c[1])])
