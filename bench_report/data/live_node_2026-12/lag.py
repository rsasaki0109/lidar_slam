"""Per-minute lateness of the live poses and of the loop corrections (lag.py OUT_DIR ...)."""
import json, re, sys
from pathlib import Path
import numpy as np
for o in map(Path, sys.argv[1:]):
    d = json.load((o / 'rec.json').open()); a = np.array(d['odom'])
    off = (a[:, 0] - a[:, 1]); base = off.min(); late = off - base
    m = ((a[:, 1] - a[0, 1]) // 60).astype(int)
    p99 = [np.percentile(late[m == i], 99) for i in range(m.max() + 1)]
    print(f'{o.name}: {len(a)} poses in {(a[-1,1]-a[0,1])/60:.1f} min; late median {1e3*np.median(late):.0f} ms, 99% {1e3*np.percentile(late,99):.0f}, max {1e3*late.max():.0f}; longest gap between poses {np.diff(a[:,1]).max():.2f} s; worst minute p99 {1e3*max(p99):.0f} ms (min {int(np.argmax(p99))})')
    l = np.array(d['loop'][:-1])  # the last path is the one /map_save publishes
    if len(l):
        g = l[:, 0] - l[:, 1] - base
        print(f'  {len(l)} corrections, submaps {int(l[-1,2])}; behind median {np.median(g):.1f} s, 90% {np.percentile(g,90):.1f}, max {g.max():.1f} at min {(l[g.argmax(),1]-a[0,1])/60:.0f}')
        for x, y in zip(l, g): print(f'    {(x[1]-a[0,1])/60:5.1f} {y:7.1f}', end='')
        print()
    t = np.array(d['tf'])[:, 0] if d['tf'] else []
    print(f'  {len(t)} tf values')
    for n in ('online_node', 'graph_based_slam_node', 'player'):
        u = np.array([(x[0], x[2], x[3]) for x in d['use'] if x[1] == n])
        if len(u): print(f'  {n}: {100*(u[-1,1]-u[0,1])/(u[-1,0]-u[0,0]):.0f}% of a core, busiest minute {100*max((u[i+6,1]-u[i,1])/(u[i+6,0]-u[i,0]) for i in range(len(u)-6)):.0f}%, memory at most {u[:,2].max():.0f} MiB')
    r = (o / 'rko.log').read_text(errors='replace')
    print('  dropped', r.count('Dropping oldest'), 'errors', r.count('rror'))
