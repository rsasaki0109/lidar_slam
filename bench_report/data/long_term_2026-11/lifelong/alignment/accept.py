"""Whether a session's alignment is taken, and how often that is right (roadmap "Aligning a session
to the store, with a check that can refuse").

  accept.py ALIGN_DIR [ALIGN_DIR ...]    (align_eval.py's output directories)

The check reads only the offsets of the session's structure from the map before it, never the
ground truth: over the cells measured at both placements, the median and the mean horizontal offset
must both fall by at least MIN_GAIN_M. Prints a line per case, then, for every ordered pair of the
placements of one session (as placed and bent, each before and after alignment), how many moves
that raise the true error by more than 0.1 m the check would take.
"""
import itertools
import json
from pathlib import Path
import sys

import numpy as np

MIN_GAIN_M = 0.05
MIN_CELLS = 10
MIN_POINTS = 100


def offsets(cells):
    return {(c[0], c[1]): float(np.hypot(c[2], c[3])) for c in cells if c[4] >= MIN_POINTS}


def takes(before, after):
    common = sorted(before.keys() & after.keys())
    if len(common) < MIN_CELLS:
        return False
    x, y = (np.array([o[c] for c in common]) for o in (before, after))
    return bool(min(np.median(x) - np.median(y), x.mean() - y.mean()) >= MIN_GAIN_M)


def main():
    rows = [(d, json.loads(p.read_text()))
            for d in sys.argv[1:] for p in sorted(Path(d).glob('*.json'))]
    placements, cases = {}, {}
    for d, r in rows:
        before, after = offsets(r['cells_before']), offsets(r['cells_after'])
        taken = takes(before, after)
        b, a = r['rmse_before_m'], r['rmse_after_m']
        cases.setdefault(r['variant'], []).append((b, a, a if taken else b, taken))
        print(f"{d} {r['k']:2d} {r['variant']:8s} {b:.3f} -> {a:.3f} "
              f"{'taken' if taken else 'refused'}")
        for name, rmse, cells in (('before', b, before), ('after', a, after)):
            placements.setdefault((d, r['k']), []).append((rmse, cells))
    for variant, values in cases.items():
        v = np.array(values, dtype=float)
        took = v[v[:, 3] == 1]
        print(f'{variant}: {len(took)} of {len(v)} taken; median RMSE {np.median(v[:, 0]):.3f} -> '
              f'{np.median(v[:, 2]):.3f} (all taken: {np.median(v[:, 1]):.3f}); worst taken change '
              f'{np.max(took[:, 1] - took[:, 0]) if len(took) else 0:+.3f} m; '
              f'{int(np.sum(v[:, 1] > v[:, 0]))} worse if all taken')
    for name, low, high in (('worse by > 0.1 m', 0.1, np.inf),
                            ('better by > 0.1 m', -np.inf, -0.1)):
        pairs = [takes(p[1], q[1]) for same in placements.values()
                 for p, q in itertools.permutations(same, 2) if low < q[0] - p[0] < high]
        print(f'pairs {name}: {sum(pairs)} of {len(pairs)} taken ({np.mean(pairs):.1%})')


if __name__ == '__main__':
    main()
