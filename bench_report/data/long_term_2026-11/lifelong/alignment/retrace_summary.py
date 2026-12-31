"""Pool the output of retrace_eval.py: retrace_summary.py OUT.jsonl [OUT.jsonl ...]"""
import json
import sys

rows = [json.loads(line) for path in sys.argv[1:] for line in open(path)]
names = sorted({name for r in rows for name in r if isinstance(r[name], dict)} - {'live'})
for name in names:
    some = [r for r in rows if name in r]

    def pooled(which):
        stood, left = (sum(r[which][key] for r in some) for key in ('stood', 'left'))
        return stood / (stood + left), left
    share, left = pooled(name)
    live_share, live_left = pooled('live')
    above = [r[name]['stood_share'] - r['live']['stood_share'] for r in some]
    print(f'{name:10s} {len(some):2d} cases: {share:.3f} of its judged removals stood '
          f'(live {live_share:.3f}), {left / live_left:.2f} of the right ones of live; '
          f'over live by more than 0.05: {sum(a > 0.05 for a in above)}, worst {max(above):+.3f}')
