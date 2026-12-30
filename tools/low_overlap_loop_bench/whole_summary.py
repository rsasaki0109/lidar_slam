"""Tables of whole.py's results.

  python whole_summary.py whole.jsonl...
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path

import numpy as np

CLOSED = (0.5, 5.0)  # m, deg: as in real_summary.py
WRONG = (2.0, 5.0)   # clearly wrong, see whole.py


def closed(gap):
    return gap[0] <= CLOSED[0] and gap[1] <= CLOSED[1]


def main():
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('results', nargs='+')
    args = parser.parse_args()
    rows = [json.loads(line) for p in args.results for line in Path(p).read_text().splitlines()]
    runs = {(r['method'], r['recording']): r for r in rows}
    methods = list(dict.fromkeys(m for m, _ in runs))
    names = sorted({n for _, n in runs})
    print('open: annotated loops the odometry alone leaves more than 0.5 m or 5 deg apart')
    print(f"{'':20}{'open loops':>12}{'kept':>10}{'gap median':>12}{'edges':>7}{'judged':>8}"
          f"{'wrong':>7}{'hours':>7}   ate per recording: " + ' '.join(f'{n:>8}' for n in names))
    for m in methods:
        of = [runs[m, n] for n in names if (m, n) in runs]
        pairs = [(g, g0) for r in of
                 for g, g0 in zip(r['gaps'], runs['none', r['recording']]['gaps'])]
        was_open = [g for g, g0 in pairs if not closed(g0)]
        was_closed = [g for g, g0 in pairs if closed(g0)]
        edges = [e for r in of for e in r['edges']]
        judged = [e for e in edges if e[5]]
        wrong = sum(e[3] > WRONG[0] or e[4] > WRONG[1] for e in judged)
        ates = [f"{runs[m, n]['ate']:8.2f}" if (m, n) in runs else f"{'-':>8}" for n in names]
        print(f"{m:20}{sum(map(closed, was_open)):>6} of{len(was_open):>3}"
              f"{sum(map(closed, was_closed)):>4} of{len(was_closed):>3}"
              f"{np.median([g[0] for g, _ in pairs]):>12.2f}{len(edges):>7}{len(judged):>8}"
              f"{wrong:>7}{sum(r['seconds'] for r in of) / 3600:>7.1f}{'':22}" + ' '.join(ates))


if __name__ == '__main__':
    main()
