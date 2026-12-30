"""Tables, the reading fixed in plan.txt and the figures of run.py's results.

  python summary.py results*.jsonl --poses poses --figures DIR
"""

from __future__ import annotations

import argparse
import json
from collections import defaultdict
from pathlib import Path

import numpy as np

import sim

NAMES = {'none': 'odometry only', 'lidar_slam': 'lidar_slam (walking preset)',
         'lidar_slam_ndt': 'lidar_slam (NDT 5 m)', 'icp_lio_sam': "LIO-SAM's ICP rule",
         'kiss': "KISS-Matcher, SAM's rule", 'kiss_open': 'KISS-Matcher, no overlap gate',
         'new': 'lidar_slam (low-overlap)',
         'lidar_slam_open': 'lidar_slam, no fitness gate',
         'new_prune': 'low-overlap + loop pruning'}
LOW_OVERLAP = ('crossing', 'backside')
FOLLOW_UP = ('lidar_slam_open', 'new_prune')  # not in plan.txt: no part in its reading


def table(rows, families):
    by_method = defaultdict(list)
    for r in rows:
        if r['family'] in families:
            by_method[r['method']].append(r)
    out = {}
    for method, rs in by_method.items():
        out[method] = {
            'drives': len(rs),
            'closed': sum(r['loops'] > 0 and r['wrong'] == 0 for r in rs),
            'with_wrong': sum(r['wrong'] > 0 for r in rs),
            'right_loops': sum(r['loops'] - r['wrong'] for r in rs),
            'wrong_loops': sum(r['wrong'] for r in rs),
            'ate': float(np.median([r['ate'] for r in rs])),
            'worst_ate': max(r['ate'] for r in rs),
            'gap': float(np.median([r['gap_m'] for r in rs]))}
    return out


def show(title, t):
    print(f'\n{title}')
    print(f"{'method':32}{'closed':>9}{'with wrong':>12}{'right/wrong loops':>19}"
          f"{'median ATE':>12}{'worst ATE':>11}{'median gap':>12}")
    for method, v in t.items():
        print(f"{NAMES[method]:32}{v['closed']:>6}/{v['drives']:<3}{v['with_wrong']:>11}"
              f"{v['right_loops']:>13}/{v['wrong_loops']:<5}{v['ate']:>12.3f}"
              f"{v['worst_ate']:>11.3f}{v['gap']:>12.3f}")


def bars(t, path):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    methods = [m for m in t if m not in ('none', 'new', 'new_prune')] + ['new']
    total = t['new']['drives']
    figure, axis = plt.subplots(figsize=(8, 4.6), dpi=200)
    for k, method in enumerate(methods):
        y = len(methods) - k
        for value, shift, color in ((t[method]['closed'], 0.18, '#257de0'),
                                    (t[method]['with_wrong'], -0.18, '#f47230')):
            axis.barh(y + shift, value, 0.32, color=color)
            axis.text(value + 0.3, y + shift, str(value), va='center', fontsize=9,
                      color='#191919')
    axis.set_yticks([len(methods) - k for k in range(len(methods))],
                    [NAMES[m] for m in methods], fontsize=9, color='#191919')
    axis.set_xlim(0, total)
    axis.set_xlabel(f'simulated drives (of {total})', fontsize=9, color='#666666')
    axis.tick_params(colors='#666666', length=0)
    axis.tick_params(axis='y', colors='#191919')
    axis.grid(axis='x', color='#e6e6e6', linewidth=0.6)
    axis.set_axisbelow(True)
    for side in ('top', 'right', 'bottom'):
        axis.spines[side].set_visible(False)
    axis.spines['left'].set_color('#cccccc')
    handles = [plt.Rectangle((0, 0), 1, 1, color=c) for c in ('#257de0', '#f47230')]
    figure.legend(handles, ['closed, no wrong loop', 'at least one wrong loop'], ncol=2,
                  loc='upper left', bbox_to_anchor=(0.01, 0.93), frameon=False, fontsize=9)
    figure.suptitle('Loop closure where the two views share little (simulated)', x=0.02,
                    ha='left', fontsize=11, color='#191919')
    figure.tight_layout(rect=(0, 0, 1, 0.9))
    figure.savefig(path)


def maps(rows, poses_dir, path, methods=('none', 'icp_lio_sam', 'kiss_open', 'new')):
    """Per family the drive whose odometry ends furthest off among those the new method closes."""
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    figure, axes = plt.subplots(len(LOW_OVERLAP), len(methods), figsize=(13, 8.0), dpi=160)
    for line, family in zip(axes, LOW_OVERLAP):
        of = {(r['seed'], r['method']): r for r in rows if r['family'] == family}
        closed = [s for s, m in of if m == 'new' and of[s, m]['loops'] and not of[s, m]['wrong']]
        seed = max(closed, key=lambda s: of[s, 'none']['gap_m'])
        drive = sim.make_drive(family, seed)
        last = len(drive.truth) - 1
        end = drive.truth[last][:2, 3]
        near = [i for i in range(last) if drive.travel[last] - drive.travel[i] >= 30]
        first = min(near, key=lambda i: np.linalg.norm((drive.truth[i] - drive.truth[last])[:3, 3]))
        middle = 0.5 * (end + drive.truth[first][:2, 3])
        for axis, method in zip(line, methods):
            r = of[seed, method]
            poses = np.load(Path(poses_dir) / f'{family}_{seed}_{method}.npz')['poses']
            # In the true frame at the start's side of the loop: what is off is the end.
            poses = drive.truth[first] @ np.linalg.inv(poses[first]) @ poses
            for indices, color in ((range(max(0, first - 4), first + 5), '#257de0'),
                                   (range(last - 8, last + 1), '#f47230')):
                p = sim.merged(drive.scans, poses, indices)
                p = p[(p[:, 2] > 0.4) & (p[:, 2] < 1.8)]
                axis.scatter(p[:, 0], p[:, 1], s=0.25, color=color, linewidths=0, rasterized=True)
            axis.set_xlim(middle[0] - 9, middle[0] + 9)
            axis.set_ylim(middle[1] - 9, middle[1] + 9)
            axis.set_aspect('equal')
            axis.set_xticks([])
            axis.set_yticks([])
            for spine in axis.spines.values():
                spine.set_color('#cccccc')
            state = 'no loop' if not r['loops'] else (
                f"{r['wrong']} wrong loop(s)" if r['wrong'] else 'loop closed')
            axis.set_title(f"{NAMES[method]}\n{state}, end {r['gap_m']:.2f} m off", fontsize=9,
                           color='#191919')
        line[0].set_ylabel(f"{family} (seed {seed})\noverlap {of[seed, 'none']['overlap']:.0%}",
                           fontsize=9, color='#191919')
    handles = [plt.Line2D([], [], marker='o', linestyle='', color=c)
               for c in ('#257de0', '#f47230')]
    figure.legend(handles, ['start of the drive', 'end of the drive'], ncol=2, loc='lower center',
                  frameon=False, fontsize=9)
    figure.suptitle('Simulated: the walls of the first and the last metres, 18 x 18 m from above',
                    x=0.02, ha='left', fontsize=11, color='#191919')
    figure.subplots_adjust(left=0.05, right=0.99, top=0.87, bottom=0.07, wspace=0.06,
                           hspace=0.2)
    figure.savefig(path)


def main():
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('results', nargs='+')
    parser.add_argument('--poses')
    parser.add_argument('--figures')
    args = parser.parse_args()
    rows = [json.loads(line) for p in args.results for line in Path(p).read_text().splitlines()]
    for family in sim.FAMILIES:
        of = [r for r in rows if r['family'] == family]
        if of:
            overlap = [r['overlap'] for r in of]
            show(f'{family}: overlap at the end {min(overlap):.2f} to {max(overlap):.2f}',
                 table(rows, (family,)))
    both = table(rows, LOW_OVERLAP)
    if 'new' not in both:
        return
    show('crossing + backside', both)
    control = table(rows, ('retrace',))
    others = max(v['closed'] for m, v in both.items() if m not in ('new', *FOLLOW_UP))
    print('\n1. closes at least 1.5 x the best other:', both['new']['closed'], 'against', others,
          both['new']['closed'] >= 1.5 * others and both['new']['closed'] > 0)
    print('2. at most 1 drive with a wrong loop:', both['new']['with_wrong'],
          both['new']['with_wrong'] <= 1)
    print(f"3. median gap below half the odometry's: {both['new']['gap']:.3f} against "
          f"{both['none']['gap']:.3f}", both['new']['gap'] < 0.5 * both['none']['gap'])
    if control:
        print('4. control:', control['new']['closed'], 'against', control['lidar_slam']['closed'],
              control['new']['closed'] >= control['lidar_slam']['closed'] - 1)
    if args.figures:
        Path(args.figures).mkdir(parents=True, exist_ok=True)
        bars(both, Path(args.figures) / 'low_overlap_loops_bars.png')
        maps(rows, args.poses, Path(args.figures) / 'low_overlap_loops_maps.png')


if __name__ == '__main__':
    main()
