"""The windows (DAY FROM_UTIME TO_UTIME) of the bags of chain.sh, as in the earlier checks."""
import json
from pathlib import Path

NCLT = Path(__file__).resolve().parents[2] / 'nclt'


def load(name):
    return json.loads((NCLT / f'{name}.json').read_text())


windows = dict(load('windows')['windows_utime'])
BASES = (('anywhere_live_windows', '2012-02-05'),
         ('anywhere_live2_windows', '2012-01-22'))
for name, base in BASES:
    checked = load(name)
    windows[base] = checked['base_window_utime']
    windows.update({day: w['in_area_utime'] for day, w in checked['sessions'].items()})
windows.update({day: w['in_area_utime'] for day, w in load('anywhere_holdout2_windows').items()})
windows['2012-05-26'][0] += 81_000_000  # 2012-05-26_trim81
windows['2013-04-05'] = load('fresh_windows')['2013-04-05']['utime']
for day in sorted(windows):
    print(day, *windows[day])
