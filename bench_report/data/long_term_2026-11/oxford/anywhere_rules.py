"""The preregistered rules of "Anchoring a session whose odometry starts tilted" on the results of
anywhere_check.sh: anywhere_rules.py RESULTS.jsonl
"""
import json
from pathlib import Path
from statistics import median
import sys

rows = [json.loads(line) for line in Path(sys.argv[1]).read_text().splitlines()]
own = {(r['label'].split('_realtime')[0], 'real time' if r['slowdown'] else 'in line', r['beyond']): r
       for r in rows if not r['label'].startswith('other_')}
other = [r for r in rows if r['label'].startswith('other_')]
names = sorted({name for name, _, _ in own})
print(len(names), 'sessions in their own store;', len({r['label'] for r in other}), 'searches elsewhere')
anchors = [(k, r) for k, r in own.items() if r['anchor_after_s'] is not None]
wrong = [(k, r['off_m_deg']) for k, r in anchors
         if r['off_m_deg'] and (r['off_m_deg'][0] > 1 or r['off_m_deg'][1] > 5)]
print('(a) anchors', len(anchors), 'wrong', wrong, 'not scored', [k for k, r in anchors if not r['off_m_deg']],
      'largest', max((r['off_m_deg'] for _, r in anchors if r['off_m_deg']), key=lambda x: x[0]))
for beyond in (0, 1):
    print('    elsewhere, beyond', beyond, 'anchored:', [(r['label'], r['anchor_after_s']) for r in other
          if r['beyond'] == beyond and r['anchor_after_s'] is not None], 'searches with a match:',
          sum(len(r['found']) for r in other if r['beyond'] == beyond))
for mode in ('in line', 'real time'):
    pairs = [(name, own[name, mode, 0], own[name, mode, 1]) for name in names]
    lost = [n for n, a, b in pairs if a['anchor_after_s'] is not None and b['anchor_after_s'] is None]
    gained = [n for n, a, b in pairs if a['anchor_after_s'] is None and b['anchor_after_s'] is not None]
    times = [(n, *(r['data_s'] if r['anchor_after_s'] is None else r['anchor_after_s'] for r in (a, b)))
             for n, a, b in pairs]
    slow = [t for t in times if t[1] > 20]
    print(f'(b) {mode}: lost {lost} gained {gained}')
    print(f'(c) {mode}: {len(slow)} slow, median {median(t[1] for t in slow)} -> {median(t[2] for t in slow)} s;',
          'over 10 s later:', [t for t in times if t[2] > t[1] + 10],
          f'; all: {median(t[1] for t in times)} -> {median(t[2] for t in times)} s')
for beyond in (0, 1):
    for kind, group in (('own', [(k[0], k[1], r) for k, r in own.items() if k[2] == beyond]),
                        ('elsewhere', [(r['label'], '', r) for r in other if r['beyond'] == beyond])):
        if not group:
            continue
        over = [(n, m, r['search_s_median'], r['searches']) for n, m, r in group if r['search_s_median'] > 1]
        print(f'(d) {kind}, beyond {beyond}: median of medians {median(r["search_s_median"] for *_, r in group)},',
              f'longest {max(r["search_s_max"] for *_, r in group)}; over 1.0 s: {over}')
