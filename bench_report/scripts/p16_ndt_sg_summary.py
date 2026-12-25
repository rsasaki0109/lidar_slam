#!/usr/bin/env python3
"""Reads scores.csv of p16_ndt_sg_loops.sh and applies the reading of data/loops_ndt_sg_2026-12-22/plan.txt."""
import csv
import math
import sys

V = ['sg05', 'ndt2_sg05', 'ndt5_sg05', 'ndt2']
d = {}
for r in csv.reader(open(sys.argv[1])):
    if r and r[0] != 'sequence':
        d.setdefault(r[0], {})[r[1]] = (float(r[2]), r[3], float(r[4]))
gm = lambda x: math.exp(sum(map(math.log, x)) / len(x))  # noqa: E731
print(f"{'trial':28}{'front':>8}" + ''.join(f'{v:>22}' for v in V))
for t, x in sorted(d.items()):
    print(f"{t:28}{x['front'][0]:8.4f}" + ''.join(
        f'{x[v][0]:9.4f} {x[v][0] / x["front"][0]:5.3f} ({x[v][1]:>2})' .rjust(22) for v in V))
print(f"{'geometric mean':28}{gm([x['front'][0] for x in d.values()]):8.4f}" +
      ''.join(f"{gm([x[v][0] for x in d.values()]):9.4f}".ljust(22).rjust(22) for v in V))
print(f"{'backend time, s':36}" + ''.join(f'{sum(x[v][2] for x in d.values()):9.1f}'.ljust(22) for v in V))
for v in ('ndt2_sg05', 'ndt5_sg05'):
    a = max(x[v][0] / x['front'][0] for x in d.values())
    b = max(x[v][0] / x['sg05'][0] for x in d.values())
    c = gm([x[v][0] for x in d.values()]) / gm([x['sg05'][0] for x in d.values()])
    e = sum(x[v][2] for x in d.values()) / sum(x['sg05'][2] for x in d.values())
    print(f'{v}: worst/front {a:.3f} (<=1.05 {a <= 1.05}), worst/sg05 {b:.3f} (<=1.02 {b <= 1.02}), '
          f'gmean/sg05 {c:.4f} (<=0.99 {c <= 0.99}), time/sg05 {e:.2f} (<=1.5 {e <= 1.5})')
