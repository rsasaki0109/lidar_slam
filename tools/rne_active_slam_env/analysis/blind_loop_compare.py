"""Judge the blind-crossing loop comparison (roadmap "Closing a loop around a blind crossing").

Usage: blind_loop_compare.py ROOT  (ROOT holds {A,B,C}_{ladder,ladder2,tunnels}; A_ladder and
A_tunnels may be links to the covariance comparison's arm A).
"""
import bisect, csv, glob, json, math, os, statistics as st, sys

ROOT = sys.argv[1]
T0 = 1.7e9


def ray(boxes, x, y, dx, dy, maxd=300.0):
    best = maxd
    for (x0, y0), (x1, y1) in boxes:
        tmin, tmax, ok = 0.0, maxd, True
        for o, d, lo, hi in ((x, dx, x0, x1), (y, dy, y0, y1)):
            if abs(d) < 1e-9:
                if not lo <= o <= hi:
                    ok = False
                    break
            else:
                a, b = sorted(((lo - o) / d, (hi - o) / d))
                tmin, tmax = max(tmin, a), min(tmax, b)
        if ok and tmin <= tmax and tmin > 1e-6:
            best = min(best, tmin)
    return best


def runs(arm):
    out = {}
    for d in glob.glob(f'{ROOT}/{arm}_*/*_frontier_info'):
        if os.path.isfile(d + '/metrics.json'):
            out[os.path.basename(d)[:-14]] = d
    return out


def truth_blind_agreement(run):
    w = json.load(open(run + '/world.json'))
    sx, sy, sth = w['start']
    c, s = math.cos(sth), math.sin(sth)
    big = [(b['min'][:2], b['max'][:2]) for b in w['boxes'][1:]
           if max(b['max'][0] - b['min'][0], b['max'][1] - b['min'][1]) > 1]
    cache, agree, n = {}, 0, 0
    for r in list(csv.DictReader(open(run + '/frames.csv')))[30::5]:
        tx, ty = float(r['truth_x']), float(r['truth_y'])
        wx, wy = sx + c * tx - s * ty, sy + s * tx + c * ty
        k = (round(wx), round(wy))
        if k not in cache:
            hx = [ray(big, wx, wy, 1, 0), ray(big, wx, wy, -1, 0)]
            hy = [ray(big, wx, wy, 0, 1), ray(big, wx, wy, 0, -1)]
            cache[k] = min(hx if sum(hx) > sum(hy) else hy) > 70
        agree += cache[k] == bool(int(r['blind']))
        n += 1
    return agree, n


def crossings_bracketed(run):
    """Blind crossings (truth geometry, >= 10 m) and how many a loop edge brackets."""
    rows = list(csv.DictReader(open(run + '/frames.csv')))
    w = json.load(open(run + '/world.json'))
    sx, sy, sth = w['start']
    c, s = math.cos(sth), math.sin(sth)
    big = [(b['min'][:2], b['max'][:2]) for b in w['boxes'][1:]
           if max(b['max'][0] - b['min'][0], b['max'][1] - b['min'][1]) > 1]
    cache = {}

    def blind(r):
        tx, ty = float(r['truth_x']), float(r['truth_y'])
        wx, wy = sx + c * tx - s * ty, sy + s * tx + c * ty
        k = (round(wx), round(wy))
        if k not in cache:
            hx = [ray(big, wx, wy, 1, 0), ray(big, wx, wy, -1, 0)]
            hy = [ray(big, wx, wy, 0, 1), ray(big, wx, wy, 0, -1)]
            cache[k] = min(hx if sum(hx) > sum(hy) else hy) > 70
        return cache[k]
    raw = [float(l.split()[0]) - T0 for l in open(run + '/slam/trajectory_raw.tum')
           if l[0] != '#']
    loops = [(int(l['from']), int(l['to']))
             for l in csv.DictReader(open(run + '/slam/loop_edges.csv'))]
    spans, start, dist, prev = [], None, 0.0, None
    for r in rows[::5]:
        p = (float(r['truth_x']), float(r['truth_y']))
        if prev:
            dist += math.hypot(p[0] - prev[0], p[1] - prev[1])
        prev = p
        b = blind(r)
        if b and start is None:
            start = (float(r['t']), dist)
        elif not b and start is not None:
            if dist - start[1] >= 10:
                spans.append((start[0], float(r['t'])))
            start = None
    br = 0
    for t0, t1 in spans:
        a, b = bisect.bisect_left(raw, t0), bisect.bisect_left(raw, t1)
        br += any(f <= a and t >= b for f, t in loops)
    return len(spans), br


A, B, C = runs('A'), runs('B'), runs('C')
keys = sorted(set(B) & set(C))
M = {arm: {k: json.load(open(d[k] + '/metrics.json')) for k in keys if k in d}
     for arm, d in (('A', A), ('B', B), ('C', C))}
print('runs', len(keys), 'A', len(M['A']))
broken = lambda m: m.get('diverged') or (m.get('final_map_ate_rmse_m') or 99) > 0.5
ag = [truth_blind_agreement(B[k]) for k in keys]
agree = sum(a for a, _ in ag) / sum(n for _, n in ag)
lad = [k for k in keys if k.startswith('ladder')]
goals = sum((M['C'][k].get('blind_loop_goals') or 0) >= 1 for k in lad)
weighted = all((M[a][k].get('blind_weighting_messages') or 0) > 0 for a in 'BC' for k in lad)
print(f'validity 1 grid/truth blind agreement {agree:.3f} (>= 0.80)')
print(f'validity 2 C ladder runs with a loop goal {goals}/{len(lad)} (>= {len(lad)/2})')
print(f'validity 3 all ladder B/C runs weighted: {weighted}')
for arm in 'ABC':
    ms = M[arm]
    if not ms:
        continue
    ate = [ms[k]['final_map_ate_rmse_m'] for k in ms]
    print(arm, 'n', len(ms), 'broken', sum(broken(ms[k]) for k in ms),
          'mean ATE', round(st.mean(ate), 4), 'median ATE', round(st.median(ate), 4),
          'median cov90', st.median([ms[k]['coverage_90_seconds'] or 1e9 for k in ms]),
          'median cov', st.median([ms[k]['coverage'] for k in ms]),
          'collisions', sum(ms[k]['collisions'] for k in ms))
nb, nc = sum(broken(M['B'][k]) for k in keys), sum(broken(M['C'][k]) for k in keys)
mb = st.mean(M['B'][k]['final_map_ate_rmse_m'] for k in keys)
mc = st.mean(M['C'][k]['final_map_ate_rmse_m'] for k in keys)
ratio = st.median(M['C'][k]['final_map_ate_rmse_m'] / M['B'][k]['final_map_ate_rmse_m']
                  for k in keys)
c90b = st.median(M['B'][k]['coverage_90_seconds'] or 1e9 for k in keys)
c90c = st.median(M['C'][k]['coverage_90_seconds'] or 1e9 for k in keys)
covb = st.median(M['B'][k]['coverage'] for k in keys)
covc = st.median(M['C'][k]['coverage'] for k in keys)
primary = nc <= nb - 2 and mc < mb
guards = ratio <= 1.05 and c90c <= 1.25 * c90b and covc >= covb - 0.02
print(f'primary: broken C {nc} vs B {nb} (need <= {nb-2}); mean ATE C {mc:.4f} vs B {mb:.4f}')
print(f'guards: median ratio {ratio:.3f} (<=1.05); cov90 C {c90c} vs 1.25*B {1.25*c90b}; '
      f'cov C {covc} vs B-0.02 {covb-0.02:.4f}')
print('PASS' if primary and guards else 'FAIL', '| primary', primary, '| guards', guards)
for arm, d in (('A', A), ('B', B), ('C', C)):
    tot = [crossings_bracketed(d[k]) for k in keys if k in d]
    if tot:
        print(arm, 'blind crossings bracketed by a loop', sum(b for _, b in tot), '/',
              sum(n for n, _ in tot))
print('\nper run: ATE A / B / C, C loop goals/reached, collisions B/C')
for k in keys:
    a = M['A'].get(k, {}).get('final_map_ate_rmse_m')
    print(f"{k:22} {a} / {M['B'][k]['final_map_ate_rmse_m']} / "
          f"{M['C'][k]['final_map_ate_rmse_m']}  {M['C'][k].get('blind_loop_goals')}/"
          f"{M['C'][k].get('blind_loops_reached')}  {M['B'][k]['collisions']}/"
          f"{M['C'][k]['collisions']}")
