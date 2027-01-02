"""The preregistered rules of "The repair and the persistent layer at a second site" on the result files here."""
import json
from pathlib import Path
from statistics import median

HERE = Path(__file__).resolve().parent
rows = [json.loads(line) for line in (HERE / 'repair.jsonl').read_text().splitlines()]
for variant in ('drift3', 'yaw3'):
    mine = [r for r in rows if r['variant'] == variant]
    off = [r for r in mine if r['repair']['off']]
    print(f'{variant}: {len(mine)} sessions, {len(off)} called off')
    for name, group in (('10 cells or more', [r for r in off if r['cells'] >= 10]),
                        ('fewer cells', [r for r in off if r['cells'] < 10])):
        if group:
            before, after = (median(r['rmse_shared_m'][i] for r in group) for i in (0, 1))
            print(f'  {name}: {len(group)}, median error {before:.2f} -> {after:.2f} m')
    taken = [r for r in mine if r['repair']['repaired']]
    print(f"  heading left, median of {len(taken)} repaired: {median(r['heading_left_deg'][1] for r in taken):.3f} deg")
    missed = [r for r in mine if not r['repair']['off']]
    print('  not called off, error m:', sorted(round(r['rmse_shared_m'][0], 2) for r in missed))
taken = [r for r in rows if r['repair']['repaired']]
print('largest rise of the error by a repair:', max(r['rmse_shared_m'][1] - r['rmse_shared_m'][0] for r in taken))
clear = [r for r in taken if not r['repair']['still_off']]
print('repaired and no longer off within 1.0 m:', sum(r['rmse_shared_m'][1] <= 1 for r in clear), 'of', len(clear))
natural = [r for r in rows if r['variant'] == 'natural']
print('as committed:', len(natural), 'called off:', [(r['site'], r['k']) for r in natural if r['repair']['off']])
votes = [json.loads(line) for line in (HERE / 'persistence.jsonl').read_text().splitlines()]
falls, kept = [], []
for row in votes:
    live, layer = (row['layers'][name] for name in ('live', 'share0.7_latest0'))
    falls.append(1 - layer['G'] / live['G'])
    kept.append(layer['S'])
    print(row['site'], row['k'], 'gone', row['gone'], 'G', live['G'], '->', layer['G'], f'({falls[-1]:.0%})',
          'S', kept[-1])
print(f'median fall of G {median(falls):.0%}, median S {median(kept)}, lowest S {min(kept)}, G falls for '
      f'{sum(f > 0 for f in falls)} of {len(falls)}')
