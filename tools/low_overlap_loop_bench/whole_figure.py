"""The trajectories of whole.py against the annotators', as a figure.

  python whole_figure.py whole.jsonl --cache clouds --poses poses --out figure.png \\
      --recordings 0019 0022 --methods none new_outdoor icp_lio_sam_tuned
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

TITLES = {'none': 'Odometry alone', 'new_outdoor': 'Low overlap, limits for streets',
          'new_outdoor_prune': 'Low overlap, streets, pruned', 'new': 'Low overlap, default limits',
          'icp_lio_sam': "LIO-SAM's rule",
          'icp_lio_sam_tuned': "LIO-SAM's rule, retuned limit"}


def aligned(points, truth):
    a, b = points.mean(0), truth.mean(0)
    u, _, vt = np.linalg.svd((points - a).T @ (truth - b))
    r = vt.T @ np.diag([1, 1, np.linalg.det(vt.T @ u.T)]) @ u.T
    return (points - a) @ r.T + b


def lengthwise(points):
    """Turned so that the longest direction is horizontal; only for the drawing."""
    flat = points[:, :2] - points[:, :2].mean(0)
    axes = np.linalg.svd(flat, full_matrices=False)[2]
    return np.c_[flat @ axes[0], flat @ [-axes[0][1], axes[0][0]], points[:, 2]]


def main():
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('results')
    parser.add_argument('--cache', type=Path, required=True)
    parser.add_argument('--poses', type=Path, required=True)
    parser.add_argument('--recordings', nargs='+', required=True)
    parser.add_argument('--methods', nargs='+', required=True)
    parser.add_argument('--out', required=True)
    args = parser.parse_args()
    runs = {(r['method'], r['recording']): r
            for r in map(json.loads, Path(args.results).read_text().splitlines())}
    fig, axes = plt.subplots(len(args.recordings), len(args.methods), squeeze=False,
                             figsize=(4.6 * len(args.methods), 2.6 * len(args.recordings)))
    for row, name in zip(axes, args.recordings):
        data = np.load(args.cache / f'{name}.poses.npz')
        truth, chunks = lengthwise(data['truth'][:, :3, 3]), data['chunks']
        for ax, method in zip(row, args.methods):
            run = runs[method, name]
            ends = [c for pair in run['loops'] for c in pair]
            keep = (chunks >= min(ends)) & (chunks <= max(ends))
            file = args.poses / f'{name}_{method}.npy'
            points = (np.load(file) if file.exists() else data['odometry'])[:, :3, 3]
            points = aligned(points[keep], truth[keep])
            ax.plot(*truth[keep][:, :2].T, color='#b9b8b2', lw=4, label="annotators' trajectory")
            ax.plot(*points[:, :2].T, color='#257de0', lw=1.4, label='estimate')
            ax.set_title(f'{TITLES[method]}\nATE {run["ate"]:.1f} m', fontsize=11, color='#222')
            ax.set_aspect('equal', 'box')
            ax.set_xticks([])
            ax.set_yticks([])
            for side in ax.spines.values():
                side.set_visible(False)
        x0, y0 = truth[:, 0].min(), truth[:, 1].min() - 60
        row[0].plot([x0, x0 + 100], [y0, y0], color='#222', lw=2)
        row[0].text(x0 + 50, y0 + 8, '100 m', ha='center', fontsize=9, color='#222')
        row[0].set_ylabel(f'recording {name[-2:].zfill(4)}', fontsize=11, color='#222')
    fig.legend(*axes[0][0].get_legend_handles_labels(), loc='lower center', ncols=2,
               frameon=False, fontsize=10)
    fig.tight_layout(rect=(0, 0.06, 1, 1))
    fig.savefig(args.out, dpi=110, facecolor='white')


if __name__ == '__main__':
    main()
