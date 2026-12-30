"""Score the repair of sessions that lie off the store (roadmap "Repairing a session that lies off
the store").

  repair.py REPAIR_DIR [REPAIR_DIR ...]    (repair_eval.py's output directories)

A session is *off* when `store assess` would call it so: at least 30% of its cells with structure
lie more than 1 m across from the map. An off session is aligned in rounds; a round's placement is
taken when the check of accept.py prefers it to the last one taken. Neither uses the ground truth.
"""
import json
from pathlib import Path
import sys

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))


def is_off(cells):
    from lidarslam.update_assessment import DEFAULTS as p
    far = [np.hypot(c[2], c[3]) > p['inspect_horizontal_offset_m']
           for c in cells if c[4] >= p['min_structure_points']]
    return bool(far) and sum(far) >= p['max_horizontal_off_cells'] * len(far)


def taken_round(cells):
    from accept import offsets, takes
    current = 0
    for i in range(1, len(cells)):
        if takes(offsets(cells[current]), offsets(cells[i])):
            current = i
    return current


def main():
    results = {}
    for d in sys.argv[1:]:
        for path in sorted(Path(d).glob('*.json')):
            r = json.loads(path.read_text())
            off, rmse = is_off(r['cells'][0]), r['rmse_m']
            end = taken_round(r['cells']) if off else 0
            still = is_off(r['cells'][end])
            results.setdefault(r['variant'], []).append((off, end, rmse[0], rmse[end], still))
            print(f"{Path(d).name} {r['k']:2d} {r['variant']:8s} {'off' if off else 'fits'} "
                  f"{' '.join(f'{e:.2f}' for e in rmse)} -> round {end}: {rmse[end]:.3f}"
                  f"{' (still off)' if still else ''}")
    for variant, rows in results.items():
        v = np.array(rows, dtype=float)
        change = (v[:, 3] - v[:, 2])[v[:, 1] > 0]
        fits = v[(v[:, 0] == 1) & (v[:, 4] == 0)]
        print(f'{variant}: {int(v[:, 0].sum())} of {len(v)} off, {len(change)} repaired; median '
              f'{np.median(v[:, 2]):.3f} -> {np.median(v[:, 3]):.3f} m; within 1 m '
              f'{int(np.sum(v[:, 2] <= 1))} -> {int(np.sum(v[:, 3] <= 1))}; worst change taken '
              f'{change.max() if len(change) else 0:+.3f} m; off and no longer flagged: '
              f'{len(fits)}, of which within 1 m {int(np.sum(fits[:, 3] <= 1))}')


if __name__ == '__main__':
    main()
