"""Tables of real.py's results, and the fitness limits chosen on the development recording.

  python real_summary.py dev.jsonl dev_elsewhere.jsonl --choose thresholds.json
  python real_summary.py loops.jsonl elsewhere.jsonl --thresholds thresholds.json
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path

import numpy as np

TUNED = ('lidar_slam_open', 'icp_lio_sam_open')


def right(error, limit=0.5):
    return error[0] <= limit and error[1] <= 5.0


def outcome(row, limit=np.inf, metres=0.5):
    """(closed, with a wrong loop) of one drive; the loops with a fitness above limit left out."""
    kept = [e for e, f in zip(row['errors'], row['fitness']) if f <= limit]
    wrong = [e for e in kept if row['elsewhere'] or not right(e, metres)]
    return bool(kept) and not wrong, bool(wrong)


def choose(rows):
    """Per method the limit with the most closed less wrong drives, a third closed at least."""
    limits = {}
    for method in TUNED:
        of = [r for r in rows if r['method'] == method]
        values = sorted({f for r in of for f in r['fitness']})
        best = None
        drives = sum(not r['elsewhere'] for r in of)
        for value in values:
            closed = sum(outcome(r, value)[0] for r in of)
            wrong = sum(outcome(r, value)[1] for r in of)
            key = (closed < drives / 3, wrong - closed, value)
            best = min(best, key) if best else key
        limits[method] = best[2]
        print(method, 'limit', best[2], 'closed minus wrong', -best[1])
    return limits


def show(rows, limits):
    names = list(dict.fromkeys(r['method'] for r in rows))
    entries = [(m, np.inf, m) for m in names]
    entries += [(m, limits[m], f'{m[:-5]}, limit {limits[m]:.3g}') for m in names if m in limits]
    groups = {'overlap < 0.5': lambda r: not r['elsewhere'] and r['overlap'] < 0.5,
              'overlap >= 0.5': lambda r: not r['elsewhere'] and r['overlap'] >= 0.5,
              'and drift >= 0.5 m': lambda r: (not r['elsewhere'] and r['overlap'] < 0.5
                                               and r['drift_m'] >= 0.5),
              'elsewhere': lambda r: r['elsewhere']}
    print(f"{'closed / with a wrong loop':32}" + ''.join(f'{g:>21}' for g in groups)
          + f"{'wrong > 1 m':>14}")
    for method, limit, name in entries:
        line = f'{name:32}'
        for test in groups.values():
            of = [outcome(r, limit) for r in rows if r['method'] == method and test(r)]
            line += f'{sum(o[0] for o in of):>10} /{sum(o[1] for o in of):>3} of{len(of):>3}'
        far = sum(outcome(r, limit, 1.0)[1] for r in rows if r['method'] == method)
        print(line + f'{far:>14}')


def main():
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('results', nargs='+')
    parser.add_argument('--choose')
    parser.add_argument('--thresholds')
    args = parser.parse_args()
    rows = [json.loads(line) for p in args.results for line in Path(p).read_text().splitlines()]
    limits = json.loads(Path(args.thresholds).read_text()) if args.thresholds else {}
    if args.choose:
        limits = choose(rows)
        Path(args.choose).write_text(json.dumps(limits, indent=1) + '\n')
    show(rows, limits)


if __name__ == '__main__':
    main()
