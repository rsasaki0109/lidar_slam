"""Loops the overlap check refuses, against the ground truth: refused.py GT_NPY LOG RUN_DIR LIMIT

LOG and RUN_DIR: a soak.py run with the check off. A loop is wrong when the distance it puts between its two submaps is more
than 3 m off the ground truth's. Lists the accepted registrations below LIMIT and all the wrong ones.
"""
from pathlib import Path
import re
import sys

import numpy as np


def accepted(log):
    lines = Path(log).read_text(errors='replace').split('\n')
    for i, line in enumerate(lines):
        pair = re.search(r'id_loop_point 1:(\d+) id_loop_point 2:(\d+)', line)
        if not pair:
            continue
        overlap = float(re.search(r'overlap_ratio:(\S+)', '\n'.join(lines[i:i + 6]))[1])
        start = next(k for k in range(i, i + 7) if 'final transformation' in lines[k]) + 1
        matrix = [re.sub(r'^\[INFO\] \[[^]]*\]: ', '', row).split() for row in lines[start:start + 4]]
        yield int(pair[1]), int(pair[2]), overlap, np.array(matrix, float)


def main():
    truth = np.load(sys.argv[1])
    truth = truth[np.isfinite(truth).all(1)]
    raw = np.loadtxt(Path(sys.argv[3]) / 'trajectory_raw.tum')
    limit = float(sys.argv[4])
    at = np.stack([np.interp(raw[:, 0], truth[:, 0] * 1e-6, truth[:, k]) for k in (1, 2, 3)], 1)
    rows = []
    for a, b, overlap, matrix in accepted(sys.argv[2]):
        if raw[b, 0] * 1e6 > truth[-1, 0]:
            continue
        moved = (matrix @ np.r_[raw[b, 1:4], 1])[:3]
        error = abs(np.linalg.norm(moved - raw[a, 1:4]) - np.linalg.norm(at[b] - at[a]))
        rows.append((a, b, overlap, float(error)))
    wrong = [r for r in rows if r[3] > 3]
    below = [r for r in rows if r[2] < limit]
    print(f'{Path(sys.argv[3]).name}: {len(rows)} accepted, {len(wrong)} wrong, {len(below)} below {limit}, '
          f'lowest right {min(r[2] for r in rows if r[3] <= 3):.3f}')
    for a, b, overlap, error in sorted(set(wrong + below)):
        print(f'  {a} {b} overlap {overlap:.3f} distance error {error:.2f} m')


if __name__ == '__main__':
    main()
