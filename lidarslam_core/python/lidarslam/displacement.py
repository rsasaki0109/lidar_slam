"""Surface displacement between two sessions of a long-term map store.

How far the surfaces seen in one session (``from``) have moved by another (``to``), measured
along the local surface normal, as in M3C2 (Lague et al., 2013). Both sessions are thinned to
POINT_LEAF_M voxels; core points on a grid of the
``from`` session that lie on a surface (curvature at most MAX_CURVATURE within NORMAL_RADIUS_M,
which leaves out foliage and clutter); at each, the normal from those points; the mean
position of each session's points in a cylinder along it (radius CYLINDER_RADIUS_M, half length
CYLINDER_HALF_M); the displacement is the ``to`` mean minus the ``from`` mean along the normal
(positive: towards the side the normal points to, outwards from the surface the sensor saw).

Each displacement has a level of detection at 95%:
``1.96 * sqrt(s_from^2 / n_from + s_to^2 / n_to) + registration``, where s and n are the spread
along the normal and the count of each session's points in the cylinder, and ``registration`` is
how well the two sessions are aligned: by default 1.96 times the robust spread (1.4826 MAD) of
all the displacements, which assumes most of the mapped surface has not moved. A displacement
larger than its level of detection is significant.

The sessions' alignment in the store is good to about a decimetre and varies along the paths. As
is usual before M3C2, the ``to`` session is re-aligned locally: one translation per TILE_M tile,
fitted robustly to the displacements of the tile's cores (:func:`_tile_shifts`). A movement that
covers a whole tile would be taken as misalignment.

Upward-facing core points (normal z above UP_Z) also give a volume: per CORE_SPACING_M square in
plan, the mean significant displacement of its up-facing cores times the square's area is a fill
(positive) or a cut (negative), summed per CELL_M cell.
"""

from __future__ import annotations

import json
from pathlib import Path
from typing import Any

import numpy as np

CORE_SPACING_M = 0.5
NORMAL_RADIUS_M = 1.0
CYLINDER_RADIUS_M = 0.5
CYLINDER_HALF_M = 2.0
MIN_POINTS = 5
UP_Z = 0.8
CELL_M = 5.0
MAX_CURVATURE = 0.02  # smallest over summed eigenvalues: a core must lie on a surface, not foliage
TILE_M = 30.0  # sessions are re-aligned by one translation per tile (0 turns it off)
POINT_LEAF_M = 0.1  # both sessions are thinned to one point per voxel of this size first
CHUNK = 4096  # cores per neighbour query (bounds memory)


def _voxel(points: np.ndarray, leaf: float) -> np.ndarray:
    _, keep = np.unique(np.floor(points / leaf).astype(np.int64), axis=0, return_index=True)
    return points[np.sort(keep)]


def _chunked(tree, cores, radius):
    """(index, neighbours) of every core, querying CHUNK cores at a time."""
    for start in range(0, len(cores), CHUNK):
        for offset, near in enumerate(tree.query_ball_point(cores[start:start + CHUNK], radius)):
            yield start + offset, near


def _normals(tree, points: np.ndarray, cores: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """Unit normals (PCA, smallest eigenvector) at the cores; ``ok`` where enough neighbours."""
    normals = np.full((len(cores), 3), np.nan)
    ok = np.zeros(len(cores), bool)
    for i, near in _chunked(tree, cores, NORMAL_RADIUS_M):
        if len(near) < 10:
            continue
        local = points[near] - points[near].mean(0)
        values, vectors = np.linalg.eigh(local.T @ local)
        if values[0] > MAX_CURVATURE * max(values.sum(), 1e-12):
            continue  # not a surface (vegetation, clutter, edges)
        normal = vectors[:, 0]
        if normal[2] < 0:  # an up-facing or sideways normal points up
            normal = -normal
        normals[i] = normal
        ok[i] = True
    return normals, ok


def _cylinder(tree, points, cores, normals):
    """Per core: count, mean and spread of the points in its cylinder along the normal."""
    reach = float(np.hypot(CYLINDER_RADIUS_M, CYLINDER_HALF_M))
    count = np.zeros(len(cores), int)
    mean = np.full(len(cores), np.nan)
    spread = np.full(len(cores), np.nan)
    for i, near in _chunked(tree, cores, reach):
        if len(near) < MIN_POINTS:
            continue
        offset = points[near] - cores[i]
        along = offset @ normals[i]
        across = np.linalg.norm(offset - np.outer(along, normals[i]), axis=1)
        inside = (np.abs(along) <= CYLINDER_HALF_M) & (across <= CYLINDER_RADIUS_M)
        if inside.sum() < MIN_POINTS:
            continue
        count[i] = int(inside.sum())
        mean[i] = float(along[inside].mean())
        spread[i] = float(along[inside].std())
    return count, mean, spread


def _tile_shifts(cores, normals, distance, iterations: int = 10):
    """Per TILE_M tile (XY), the translation t of the ``to`` session that best explains the
    displacements (d ~ n . t, Huber-weighted at 0.1 m, so that what moved locally does not pull
    it): what is left of the sessions' misalignment there. Along a direction no normal of the
    tile constrains, t stays 0 (least squares of minimum norm); tiles with fewer than 50 cores
    keep t = 0."""
    shift = np.zeros((len(cores), 3))
    tiles = np.floor(cores[:, :2] / TILE_M).astype(np.int64)
    _, inverse = np.unique(tiles, axis=0, return_inverse=True)
    for tile in range(inverse.max() + 1):
        members = np.where(inverse.ravel() == tile)[0]
        if len(members) < 50:
            continue
        n, d = normals[members], distance[members]
        weights = np.ones(len(members))
        for _ in range(iterations):
            root = np.sqrt(weights)[:, None]
            t = np.linalg.lstsq(n * root, d * root[:, 0], rcond=0.1)[0]
            residual = np.abs(n @ t - d)
            weights = np.minimum(1.0, 0.1 / np.maximum(residual, 1e-9))
        shift[members] = t
    return shift


def displacement(from_points: np.ndarray, to_points: np.ndarray,
                 registration: float | None = None) -> dict[str, np.ndarray | float]:
    """M3C2 displacements of ``to_points`` against ``from_points`` (N x 3, one frame)."""
    from scipy.spatial import cKDTree

    from_points = _voxel(np.asarray(from_points, dtype=float), POINT_LEAF_M)
    to_points = _voxel(np.asarray(to_points, dtype=float), POINT_LEAF_M)
    cores = _voxel(from_points, CORE_SPACING_M)
    from_tree, to_tree = cKDTree(from_points), cKDTree(to_points)
    normals, ok = _normals(from_tree, from_points, cores)
    cores, normals = cores[ok], normals[ok]
    n_from, mean_from, s_from = _cylinder(from_tree, from_points, cores, normals)
    n_to, mean_to, s_to = _cylinder(to_tree, to_points, cores, normals)
    seen = (n_from >= MIN_POINTS) & (n_to >= MIN_POINTS)
    cores, normals = cores[seen], normals[seen]
    n_from, mean_from, s_from = n_from[seen], mean_from[seen], s_from[seen]
    n_to, mean_to, s_to = n_to[seen], mean_to[seen], s_to[seen]
    distance = mean_to - mean_from
    shift = np.zeros((len(distance), 3))
    if TILE_M > 0 and len(distance):
        shift = _tile_shifts(cores, normals, distance)
        distance = distance - np.einsum('ij,ij->i', normals, shift)
    if registration is None:
        median = np.median(distance) if len(distance) else 0.0
        registration = float(1.96 * 1.4826 * np.median(np.abs(distance - median))) if len(
            distance) else 0.0
    lod = 1.96 * np.sqrt(s_from ** 2 / n_from + s_to ** 2 / n_to) + registration
    return {'cores': cores, 'normals': normals, 'distance': distance, 'lod': lod,
            'tile_shift': shift,
            'significant': np.abs(distance) > lod, 'n_from': n_from, 'n_to': n_to,
            'registration': float(registration)}


def summarize(result: dict[str, Any]) -> dict[str, Any]:
    """Counts, the distribution of displacements and the cut and fill volumes per cell."""
    distance, significant = result['distance'], result['significant']
    up = result['normals'][:, 2] > UP_Z
    area = CORE_SPACING_M ** 2
    cells: dict[tuple[int, int], list[float]] = {}
    squares: dict[tuple[int, int], list[float]] = {}  # plan squares: one volume each
    for core, d in zip(result['cores'][up & significant], distance[up & significant]):
        squares.setdefault((int(np.floor(core[0] / CORE_SPACING_M)),
                            int(np.floor(core[1] / CORE_SPACING_M))), []).append(float(d))
    for (sx, sy), values in squares.items():
        d = float(np.mean(values))
        key = (int(np.floor(sx * CORE_SPACING_M / CELL_M)), int(np.floor(sy * CORE_SPACING_M / CELL_M)))
        entry = cells.setdefault(key, [0.0, 0.0, 0])
        entry[0 if d > 0 else 1] += d * area
        entry[2] += len(values)
    return {
        'core_points': int(len(distance)),
        'registration_m': round(result['registration'], 4),
        'median_lod_m': round(float(np.median(result['lod'])), 4) if len(distance) else None,
        'significant_share': round(float(significant.mean()), 4) if len(distance) else None,
        'significant_up_share': round(float(significant[up].mean()), 4) if up.any() else None,
        'abs_distance_p50_p95_m': ([round(float(v), 4) for v in
                                    np.percentile(np.abs(distance), [50, 95])]
                                   if len(distance) else None),
        'fill_m3': round(sum(c[0] for c in cells.values()), 2),
        'cut_m3': round(sum(c[1] for c in cells.values()), 2),
        'cells': [{'x': k[0] * CELL_M, 'y': k[1] * CELL_M, 'fill_m3': round(v[0], 3),
                   'cut_m3': round(v[1], 3), 'core_points': v[2]}
                  for k, v in sorted(cells.items())],
    }


def session_points(store, session_ids: list[str]) -> dict[str, np.ndarray]:
    """Each named session's points in the store frame (all its points, removed or not)."""
    points = store.points()
    index = {entry['id']: i for i, entry in enumerate(store.sessions)}
    return {sid: points['xyz'][points['session'] == index[sid]].astype(np.float64)
            for sid in session_ids}


def write(result: dict[str, Any], summary: dict[str, Any], out: str | Path) -> None:
    """``displacement.npz`` (cores, normals, distance, lod, significant), ``summary.json``,
    ``cells.csv`` and ``displacement.pcd`` (x y z distance lod significant, ASCII) in ``out``."""
    out = Path(out)
    out.mkdir(parents=True, exist_ok=True)
    np.savez_compressed(out / 'displacement.npz', **{
        k: v for k, v in result.items() if isinstance(v, np.ndarray)})
    (out / 'summary.json').write_text(json.dumps(summary, indent=2) + '\n')
    with (out / 'cells.csv').open('w') as handle:
        handle.write('x,y,fill_m3,cut_m3,core_points\n')
        for c in summary['cells']:
            handle.write(f"{c['x']},{c['y']},{c['fill_m3']},{c['cut_m3']},{c['core_points']}\n")
    n = len(result['distance'])
    with (out / 'displacement.pcd').open('w') as handle:
        handle.write('# .PCD v0.7\nVERSION 0.7\nFIELDS x y z distance lod significant\n'
                     'SIZE 4 4 4 4 4 4\nTYPE F F F F F F\nCOUNT 1 1 1 1 1 1\n'
                     f'WIDTH {n}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS {n}\nDATA ascii\n')
        rows = np.c_[result['cores'], result['distance'], result['lod'],
                     result['significant'].astype(float)]
        np.savetxt(handle, rows, fmt='%.4f')
