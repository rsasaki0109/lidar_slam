#!/usr/bin/env python3
r"""Sector consistency of each scan against the local map (offline prototype).

A moving object that fills part of the scan pulls scan matching one way while the static scene
pulls it another. This measures that conflict per scan from an odometry cache (``odometry.npz``,
as ``run_truck_scenario.py`` and ``render_degeneracy_real_demo.py`` write it):

1. The local map is the previous ``--map-scans`` deskewed scans, placed with the estimated
   poses; planar points get a normal.
2. The scan's points are split into ``--sectors`` azimuth sectors (in the LiDAR frame): equal
   angles when the scan covers more than 270 degrees, else equal point counts (a forward-looking
   LiDAR such as a Livox Avia would leave most angular sectors empty). For each sector, a
   point-to-plane translation correction ``delta_s`` and its information ``H_s``; the same for
   the rest of the scan (``delta_r``, ``H_r``).
3. The disagreement is ``delta_s - delta_r`` measured in metres along the directions that the
   combined information ``A = (H_s^-1 + H_r^-1)^-1`` observes: eigenvalues of at least
   ``--min-information-share`` of its largest. Directions neither side sees (a corridor's
   axis) are left out, because their corrections are noise.

The scan's value is the largest over its sectors. Writes a CSV (time, value, sector) and prints
the 1 s median's distribution. See docs/research/truck-alongside-simulation-2026-12.md.

  python3 tools/rne_active_slam_env/sector_consistency.py /tmp/truck/odometry.npz \\
      /tmp/truck/sector_consistency.csv
"""

from __future__ import annotations

import argparse
from pathlib import Path
import sys

import numpy as np
from scipy.spatial import cKDTree


def quat_to_matrix(q: np.ndarray) -> np.ndarray:
    """Return the rotation matrix of a quaternion given as x, y, z, w."""
    x, y, z, w = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def voxel(points: np.ndarray, size: float) -> np.ndarray:
    """Keep the first point of each voxel."""
    keys = np.floor(points / size).astype(np.int64)
    _, index = np.unique(keys, axis=0, return_index=True)
    return points[np.sort(index)]


def normals(points: np.ndarray, tree: cKDTree, k: int = 10) -> tuple[np.ndarray, np.ndarray]:
    """Return PCA normals over k neighbours and the planarity (l2 - l1) / l3."""
    _, index = tree.query(points, k=k)
    centred = points[index] - points[index].mean(axis=1, keepdims=True)
    values, vectors = np.linalg.eigh(np.einsum('nki,nkj->nij', centred, centred))
    planarity = (values[:, 1] - values[:, 0]) / np.maximum(values[:, 2], 1e-12)
    return vectors[:, :, 0], planarity


def azimuth_sectors(azimuth: np.ndarray, sectors: int) -> np.ndarray:
    """Return each point's sector: equal angles over a full turn, else equal point counts."""
    width = 2 * np.pi / sectors
    if len(azimuth) == 0:
        return np.zeros(0, int)
    # The largest gap between neighbouring azimuths tells how much of the turn the scan covers.
    ordered = np.sort(azimuth)
    gaps = np.diff(np.concatenate([ordered, ordered[:1] + 2 * np.pi]))
    if 2 * np.pi - gaps.max() > np.radians(270.0):
        return ((azimuth + 0.5 * width) // width).astype(int) % sectors
    # Unwrap at the largest gap, then split by rank.
    start = ordered[(int(np.argmax(gaps)) + 1) % len(ordered)]
    unwrapped = (azimuth - start) % (2 * np.pi)
    rank = np.argsort(np.argsort(unwrapped))
    return (rank * sectors // len(azimuth)).astype(int)


def sector_disagreement(normal: np.ndarray, residual: np.ndarray, sector: np.ndarray,
                        sectors: int, min_share: float, min_points: int = 100
                        ) -> tuple[float, int]:
    """Return the largest sector-vs-rest disagreement [m] and its sector (-1: none)."""
    h_all = normal.T @ normal
    b_all = normal.T @ residual
    reg = 1e-6 * max(float(np.trace(h_all)), 1.0) * np.eye(3)
    worst, worst_sector = 0.0, -1
    for s in range(sectors):
        sel = sector == s
        if sel.sum() < min_points or (~sel).sum() < min_points:
            continue
        h_s, b_s = normal[sel].T @ normal[sel], normal[sel].T @ residual[sel]
        h_r, b_r = h_all - h_s, b_all - b_s
        diff = np.linalg.solve(h_r + reg, b_r) - np.linalg.solve(h_s + reg, b_s)
        combined = np.linalg.inv(np.linalg.inv(h_s + reg) + np.linalg.inv(h_r + reg))
        values, vectors = np.linalg.eigh(combined)
        keep = values >= min_share * values.max()
        value = float(np.linalg.norm(vectors[:, keep].T @ diff))
        if value > worst:
            worst, worst_sector = value, s
    return worst, worst_sector


def main(argv: list[str] | None = None) -> int:
    """Measure every scan of an odometry cache and write the CSV."""
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('odometry', type=Path, help='odometry.npz')
    parser.add_argument('output', type=Path, help='CSV to write')
    parser.add_argument('--map-scans', type=int, default=10)
    parser.add_argument('--sectors', type=int, default=4)
    parser.add_argument('--voxel', type=float, default=0.25, help='scan voxel [m]')
    parser.add_argument('--max-distance', type=float, default=0.5,
                        help='correspondence distance [m]')
    parser.add_argument('--min-information-share', type=float, default=0.02)
    args = parser.parse_args(argv)

    data = np.load(args.odometry)
    scans = np.split(data['scan_points'].astype(float), np.cumsum(data['scan_sizes'])[:-1])
    extrinsic = data['lidar2base']
    r_lb, t_lb = quat_to_matrix(extrinsic[:4]), extrinsic[4:7]
    world, local = [], []
    for pose, scan in zip(data['pose'], scans):
        scan = voxel(scan, args.voxel) if len(scan) else scan
        scan = scan[np.linalg.norm(scan, axis=1) > 1.0]
        world.append((scan @ r_lb.T + t_lb) @ quat_to_matrix(pose[3:7]).T + pose[:3])
        local.append(scan)
    rows = []
    for k in range(args.map_scans + 20, len(world)):
        local_map = voxel(np.concatenate(world[k - args.map_scans:k]), 0.15)
        tree = cKDTree(local_map)
        map_normals, planarity = normals(local_map, tree)
        distance, index = tree.query(world[k], distance_upper_bound=args.max_distance)
        ok = np.isfinite(distance)
        ok[ok] &= planarity[index[ok]] > 0.5
        normal = map_normals[index[ok]]
        residual = np.einsum('ij,ij->i', normal, world[k][ok] - local_map[index[ok]])
        sector = azimuth_sectors(np.arctan2(local[k][ok, 1], local[k][ok, 0]), args.sectors)
        value, worst = sector_disagreement(normal, residual, sector, args.sectors,
                                           args.min_information_share)
        rows.append((data['time_ns'][k] * 1e-9, value, worst))
    with open(args.output, 'w', encoding='utf-8') as f:
        f.write('time,disagreement_m,sector\n')
        for t, value, worst in rows:
            f.write(f'{t:.6f},{value:.6f},{worst}\n')
    values = np.array([r[1] for r in rows])
    median_1s = np.array([np.median(values[max(0, i - 9):i + 1]) for i in range(len(values))])
    print(f'{args.odometry}: {len(values)} scans; 1 s median: '
          f'99 % {np.percentile(median_1s, 99):.4f} m, largest {median_1s.max():.4f} m')
    return 0


if __name__ == '__main__':
    sys.exit(main())
