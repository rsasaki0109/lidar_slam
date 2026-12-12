#!/usr/bin/env python3
# Copyright 2026 Sasaki
# All rights reserved.
#
# Software License Agreement (BSD 2-Clause Simplified License)
#
# Redistribution and use in source and binary forms, with or without
# modification, are permitted provided that the following conditions
# are met:
#
#  * Redistributions of source code must retain the above copyright
#    notice, this list of conditions and the following disclaimer.
#  * Redistributions in binary form must reproduce the above
#    copyright notice, this list of conditions and the following
#    disclaimer in the documentation and/or other materials provided
#    with the distribution.
#
# THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
# "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
# LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
# FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
# COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
# INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
# BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
# LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
# CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
# LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
# ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
# POSSIBILITY OF SUCH DAMAGE.
r"""Render the eigenvalue-based degeneracy detection demo on a real log.

HILTI 2022 ``exp07_long_corridor`` (Hesai PandarXT-32, handheld): the walk
starts in an open hall and goes down a long corridor. Three stages:

1. **Odometry.** RKO-LIO runs over the ROS 1 bag through the ROS-free
   ``lidarslam`` package (``lidarslam_core``), with the repository's HILTI
   configuration. Each scan yields a pose, the deskewed scan and the pose
   covariance, which RKO-LIO fills from the final ICP Hessian
   (``Cov = V diag(1/lambda) V^T``). Cached in ``odometry.npz``.
2. **Detector.** ``localizability_frames --covariance`` (built from
   ``localizability_frames.cpp`` next to this script) inverts each covariance
   and classifies it with graph_based_slam's own headers, as the backend
   does with ``use_odom_input``: ``odometry_covariance_localizability.hpp``,
   ``localizability_analysis.hpp`` and ``persistent_weak_direction.hpp``.
   With ``--source covariance`` the video shows the translation-only
   observability (``analyzeTranslationObservability``), which is meaningful
   when RKO-LIO runs with ``--rko-param point_to_plane_diagnostics=true``;
   ``--metric full`` shows the six-direction classification instead.
3. **Render.** One frame per ``--stride`` scans, then an MP4 and a GIF.

Reproduce::

    pip install ./lidarslam_core
    g++ -std=c++14 -O2 -Igraph_based_slam/include -I/usr/include/eigen3 \
      tools/readme_media/degeneracy_demo/localizability_frames.cpp -o /tmp/localizability_frames
    python3 tools/readme_media/degeneracy_demo/render_degeneracy_real_demo.py \
      --bag exp07_long_corridor.bag --tool /tmp/localizability_frames --out /tmp/exp07_demo
"""

from __future__ import annotations

import argparse
import csv
import shutil
import subprocess
import sys
from pathlib import Path

import numpy as np

AXES = ['tx', 'ty', 'tz', 'roll', 'pitch', 'yaw']
CATEGORY_NAMES = ['well-conditioned', 'degenerate', 'non-observable']
CATEGORY_COLORS = ['#0aac23', '#dc3c3d', '#f18a59']
INK = '#191919'
INK_2 = '#666666'
GRID = '#e7e7e7'
AXIS = '#c2c2c2'
MAP = '#b4b4b4'
LINE = '#257de0'
WELL_CONDITIONED_RATIO = 1.5e-5  # LocalizabilityThresholds::well_conditioned_ratio
TRANSLATION_WEAK_RATIO = 0.06  # LocalizabilityThresholds::translation_weak_ratio
CONFIRM_SCANS = 3  # weak scans in a row before a translation-weak axis counts as confirmed

REPO = Path(__file__).resolve().parents[3]
DEFAULT_PARAMS = REPO / 'configs' / 'hilti2022' / 'rko_lio_hilti2022_pandar.yaml'


# ---------------------------------------------------------------------------
# Stage 1: odometry


def parse_value(text):
    """Return a ``--rko-param`` value as a bool, int, float or string."""
    if text.lower() in ('true', 'false'):
        return text.lower() == 'true'
    for kind in (int, float):
        try:
            return kind(text)
        except ValueError:
            pass
    return text


def run_odometry(bag, params_path, lidar_topic, imu_topic, voxel, cache, overrides=()):
    """Run RKO-LIO over the bag; cache poses, covariances and deskewed scans."""
    from lidarslam import odometry

    params = odometry.load_parameters(params_path)
    for item in overrides:
        name, _, value = item.partition('=')
        params[name] = parse_value(value)
    params.update({'lidar_topic': lidar_topic, 'imu_topic': imu_topic,
                   'base_frame': 'base_link', 'publish_deskewed_scan': True,
                   'deskewed_scan_voxel_size': voxel})
    lidar2base = params['extrinsic_lidar2base_quat_xyzw_xyz']
    times, poses, covariances, scans = [], [], [], []

    def keep(output, _state):
        times.append(output['time_ns'])
        poses.append(output['pose'])
        covariances.append(output['pose_covariance'])
        scans.append(np.asarray(output.get('deskewed_scan', np.zeros((0, 3))), np.float32))

    odometry.drive(bag, params, keep)
    sizes = np.array([len(s) for s in scans])
    np.savez_compressed(cache, time_ns=np.array(times, np.int64), pose=np.array(poses),
                        covariance=np.array(covariances), scan_sizes=sizes,
                        scan_points=np.concatenate(scans), lidar2base=np.array(lidar2base))
    print(f'odometry: {len(times)} scans -> {cache}', file=sys.stderr)


def load_odometry(cache):
    """Return the cached odometry as a dict with the scans split per frame."""
    data = np.load(cache)
    splits = np.cumsum(data['scan_sizes'])[:-1]
    return {'time_ns': data['time_ns'], 'pose': data['pose'], 'covariance': data['covariance'],
            'scans': np.split(data['scan_points'], splits), 'lidar2base': data['lidar2base']}


# ---------------------------------------------------------------------------
# Stage 2: the backend's detector


def plane_correspondences(scans, positions, max_points, map_scans, seed):
    """Point-to-plane correspondences of each scan against the map of the scans before it.

    The map is the previous ``map_scans`` scans placed by the odometry. A scan point gets a
    plane when its 10 nearest map points lie within 1 m and are flat (smallest PCA eigenvalue
    under 2 % of the sum). Points are expressed relative to the sensor on world-aligned axes, so
    the twist is about the sensor and its translation part is a world direction.
    Yields ``(frame, points, normals, offsets)``; the first scan has no map and yields nothing.
    """
    from scipy.spatial import cKDTree

    rng = np.random.default_rng(seed)
    for k in range(1, len(scans)):
        map_points = np.concatenate(scans[max(0, k - map_scans):k])
        tree = cKDTree(map_points)
        pts = scans[k]
        if len(pts) > max_points:
            pts = pts[np.sort(rng.choice(len(pts), max_points, replace=False))]
        dist, idx = tree.query(pts, k=10)
        ok = dist[:, -1] < 1.0
        pts, idx = pts[ok], idx[ok]
        nbrs = map_points[idx]
        centre = nbrs.mean(axis=1)
        local = nbrs - centre[:, None, :]
        vals, vecs = np.linalg.eigh(np.einsum('nki,nkj->nij', local, local))
        flat = vals[:, 0] < 0.02 * vals.sum(axis=1)
        normals = vecs[flat, :, 0]
        offsets = np.einsum('ni,ni->n', normals, pts[flat] - centre[flat])
        yield k, pts[flat] - positions[k], normals, offsets


def run_detector(tool, odom, out_dir, source, max_points=3000, map_scans=40, seed=7):
    """Run ``localizability_frames``; return one dict per scan.

    ``source`` ``plane``: the point-to-plane Hessian of each scan against the local map
    (default mode of the tool). ``covariance``: the inverse of RKO-LIO's pose covariance
    (``--covariance``), as the backend reads it.
    """
    lines = []
    if source == 'covariance':
        for k, covariance in enumerate(odom['covariance']):
            lines.append(f'{k} ' + ' '.join(repr(float(v)) for v in covariance))
        command = [str(tool), '--covariance']
    else:
        scans, positions = world_scans(odom)
        lines.append('0 0 0 0 0 0 1 0')  # placeholder for the first scan, which has no map
        for k, pts, normals, offsets in plane_correspondences(
                scans, positions, max_points, map_scans, seed):
            for p, n, o in zip(pts, normals, offsets):
                lines.append(f'{k} {p[0]:.4f} {p[1]:.4f} {p[2]:.4f} '
                             f'{n[0]:.6f} {n[1]:.6f} {n[2]:.6f} {o:.5f}')
        command = [str(tool)]
    result = subprocess.run(command, input='\n'.join(lines).encode(),
                            capture_output=True, check=True)
    out_dir.mkdir(parents=True, exist_ok=True)
    (out_dir / 'localizability.csv').write_bytes(result.stdout)
    frames = []
    for row in csv.DictReader(result.stdout.decode().splitlines()):
        directions = []
        for i in range(6):
            directions.append({
                'lambda': float(row[f'lambda{i}']),
                'contrib': float(row[f'contrib{i}']),
                'category': int(row[f'category{i}']),
                'vector': np.array([float(row[f'v{i}_{k}']) for k in range(6)]),
            })
        available = row['points'] == '1' if source == 'covariance' else int(row['points']) > 100
        translation = {
            'valid': available and row['t_valid'] == '1',
            'ratio': float(row['t_ratio']),
            'weak': row['t_weak'] == '1',
            'direction': np.array([float(row[f't_dir{k}']) for k in range(3)]),
        }
        frames.append({'available': available, 'directions': directions,
                       'consecutive': int(row['consecutive']),
                       'confirmed': row['confirmed'] == '1',
                       'translation': translation})
    run = 0
    for frame in frames:
        t = frame['translation']
        run = run + 1 if t['valid'] and t['weak'] else 0
        t['consecutive'] = run
        t['confirmed'] = run >= CONFIRM_SCANS
    return frames


def translation_spectrum(covariance):
    """Return the rotation-marginalized translation spectrum of ``H = covariance^-1``.

    All three eigenvalues (over trace(H_tt)) and eigenvectors, weakest first. The detector
    only reports the weakest; the bar panel shows all three.
    """
    h = np.linalg.inv(np.asarray(covariance, float).reshape(6, 6))
    h = 0.5 * (h + h.T)
    schur = h[:3, :3] - h[:3, 3:] @ np.linalg.solve(h[3:, 3:], h[3:, :3])
    values, vectors = np.linalg.eigh(0.5 * (schur + schur.T))
    return np.maximum(values, 0.0) / np.trace(h[:3, :3]), vectors


# ---------------------------------------------------------------------------
# Stage 3: render


def quat_to_matrix(q):
    """Rotation matrix of a quaternion given as x, y, z, w."""
    x, y, z, w = q
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def world_scans(odom):
    """Each deskewed scan in the odometry frame, and the sensor positions."""
    ext = odom['lidar2base']
    r_lb, t_lb = quat_to_matrix(ext[:4]), ext[4:7]
    out = []
    for pose, scan in zip(odom['pose'], odom['scans']):
        r_wb = quat_to_matrix(pose[3:7])
        base = scan.astype(float) @ r_lb.T + t_lb
        out.append(base @ r_wb.T + pose[:3])
    return out, odom['pose'][:, :3].copy()


def view_rotation(positions):
    """2D rotation that lays the walk's principal direction along +x."""
    xy = positions[:, :2] - positions[:, :2].mean(axis=0)
    _, _, vt = np.linalg.svd(xy, full_matrices=False)
    d = vt[0]
    if d @ (xy[-1] - xy[0]) < 0:
        d = -d
    return np.array([[d[0], d[1]], [-d[1], d[0]]])


def estimate_normals(points, k=12):
    """Estimate unit normals by PCA over the k nearest neighbours."""
    from scipy.spatial import cKDTree

    tree = cKDTree(points)
    _, idx = tree.query(points, k=min(k, len(points)))
    nbrs = points[idx] - points[idx].mean(axis=1, keepdims=True)
    cov = np.einsum('nki,nkj->nij', nbrs, nbrs)
    _, vecs = np.linalg.eigh(cov)
    return vecs[:, :, 0]


def dominant_axis(vector):
    """Name and share (squared) of the largest component of a twist-space eigenvector."""
    shares = vector ** 2 / max(float(vector @ vector), 1e-300)
    k = int(np.argmax(shares))
    return AXES[k], float(shares[k])


def flat_map(points, z_lo, z_hi, cell=0.1):
    """Points of the band z_lo..z_hi, one per cell of a 2D grid."""
    band = points[(points[:, 2] > z_lo) & (points[:, 2] < z_hi)]
    if not len(band):
        return band[:, :2]
    keys = np.floor(band[:, :2] / cell).astype(np.int64)
    _, first = np.unique(keys, axis=0, return_index=True)
    return band[np.sort(first), :2]


def render(out_dir, odom, frames, stride, title_note, compare=None, metric='translation'):
    """Draw one PNG per rendered scan; return the frame directory.

    ``compare``: frames of the other Hessian source, drawn as a grey line on the timeline.
    ``metric``: ``translation`` shows the rotation-marginalized translation observability
    (``analyzeTranslationObservability``, needs the covariance source); ``full`` shows the
    six-direction ``lambda / trace(H)`` classification.
    """
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.patches import FancyArrowPatch

    plt.rcParams.update({'font.family': 'DejaVu Sans', 'font.size': 11,
                         'axes.edgecolor': AXIS, 'axes.labelcolor': INK_2,
                         'xtick.color': INK_2, 'ytick.color': INK_2})
    scans, positions = world_scans(odom)
    rot = view_rotation(positions)
    origin = positions[0, :2]

    def to_view(xy):
        return (xy - origin) @ rot.T

    path = to_view(positions[:, :2])
    times = (odom['time_ns'] - odom['time_ns'][0]) * 1e-9
    translation = metric == 'translation'
    if translation:
        available = np.array([f['translation']['valid'] for f in frames])
        min_contrib = np.array([max(f['translation']['ratio'], 1e-12) if f['translation']['valid']
                                else np.nan for f in frames])
        confirmed = np.array([f['translation']['confirmed'] for f in frames])
        threshold, threshold_text = TRANSLATION_WEAK_RATIO, 'threshold 0.06'
    else:
        available = np.array([f['available'] for f in frames])
        min_contrib = np.array([max(f['directions'][0]['contrib'], 1e-12) if f['available']
                                else np.nan for f in frames])
        confirmed = np.array([f['confirmed'] for f in frames])
        threshold, threshold_text = WELL_CONDITIONED_RATIO, 'threshold 1.5e-5'
    other = None
    if compare is not None:
        other = np.array([max(f['directions'][0]['contrib'], 1e-12) if f['available']
                          else np.nan for f in compare])
    cmap = matplotlib.colormaps['Blues']

    # The map as it grows: per scan, its wall band (0.3 m below to 1.5 m above the sensor).
    band = [to_view(flat_map(s, p[2] - 0.3, p[2] + 1.5, cell=0.15))
            for s, p in zip(scans, positions)]
    pad = 6.0
    xlim = (path[:, 0].min() - pad, path[:, 0].max() + pad)
    span_y = (xlim[1] - xlim[0]) * 0.235
    ylim = (path[:, 1].mean() - span_y / 2, path[:, 1].mean() + span_y / 2)

    frame_dir = out_dir / 'frames'
    if frame_dir.exists():
        shutil.rmtree(frame_dir)
    frame_dir.mkdir()
    grown = np.zeros((0, 2))
    rendered = 0
    for k in range(len(frames)):
        grown = np.vstack([grown, band[k]]) if len(band[k]) else grown
        if k % stride:
            continue
        if len(grown) > 60000:
            keys = np.floor(grown / 0.15).astype(np.int64)
            _, first = np.unique(keys, axis=0, return_index=True)
            grown = grown[np.sort(first)]
        frame = frames[k]
        fig = plt.figure(figsize=(12.8, 7.2), dpi=100, facecolor='white')
        grid = fig.add_gridspec(2, 2, height_ratios=[1.0, 1.15], width_ratios=[1, 1.25],
                                left=0.06, right=0.98, top=0.85, bottom=0.08,
                                hspace=0.42, wspace=0.22)
        fig.text(0.06, 0.957, 'Eigenvalue-based degeneracy detection on a real corridor'
                 + (': translation observability' if translation else ''),
                 fontsize=18, color=INK, weight='bold')
        fig.text(0.06, 0.92, title_note, fontsize=11, color=INK_2)

        ax = fig.add_subplot(grid[0, :])
        if len(grown):
            ax.scatter(grown[:, 0], grown[:, 1], s=1.2, color=MAP, linewidths=0, zorder=1)
        ax.plot(path[:k + 1, 0], path[:k + 1, 1], color=INK_2, lw=2, zorder=2)
        here = path[k]
        if translation and frame['translation']['valid']:
            t = frame['translation']
            direction = t['direction']
            # Each point's normal along the weak translation direction: how much that point
            # constrains it.
            pts = scans[k]
            pts = pts[np.linalg.norm(pts - positions[k], axis=1) < 25.0]
            if len(pts) > 20:
                along = np.abs(estimate_normals(pts) @ direction)
                wall = (pts[:, 2] > positions[k, 2] - 0.3) & (pts[:, 2] < positions[k, 2] + 1.5)
                xy = to_view(pts[wall, :2])
                order = np.argsort(along[wall])
                ax.scatter(xy[order, 0], xy[order, 1], s=6,
                           c=cmap(0.3 + 0.7 * np.clip(along[wall][order], 0, 1)),
                           linewidths=0, zorder=3)
            category = 1 if t['weak'] else 0
            if t['weak'] and np.linalg.norm(direction[:2]) > 0.5:
                d = rot @ direction[:2]
                d = d / max(np.linalg.norm(d), 1e-9) * 5.0
                for sign in (1, -1):
                    ax.add_patch(FancyArrowPatch(
                        (here[0], here[1]), (here[0] + sign * d[0], here[1] + sign * d[1]),
                        arrowstyle='-|>', mutation_scale=18, lw=2.5,
                        color=CATEGORY_COLORS[1], zorder=6))
            axis = 'xyz'[int(np.argmax(np.abs(direction)))]
            label = (f'TRANSLATION WEAK along {axis} ({t["ratio"]:.3f})'
                     if t['weak'] else 'translation constrained in every direction')
            status_color = CATEGORY_COLORS[category]
        elif not translation and frame['available']:
            weakest = frame['directions'][0]
            category = weakest['category']
            axis_name, share = dominant_axis(weakest['vector'])
            # Each point's share of its Jacobian [n, p x n] along the weakest eigenvector:
            # how much that point constrains the direction H is weakest in.
            pts = scans[k]
            near = np.linalg.norm(pts - positions[k], axis=1) < 25.0
            pts = pts[near]
            if len(pts) > 20:
                normals = estimate_normals(pts)
                jac = np.hstack([normals, np.cross(pts - positions[k], normals)])
                along = np.abs(jac @ weakest['vector']) / np.linalg.norm(jac, axis=1)
                wall = (pts[:, 2] > positions[k, 2] - 0.3) & (pts[:, 2] < positions[k, 2] + 1.5)
                xy = to_view(pts[wall, :2])
                order = np.argsort(along[wall])
                ax.scatter(xy[order, 0], xy[order, 1], s=6,
                           c=cmap(0.3 + 0.7 * np.clip(along[wall][order], 0, 1)),
                           linewidths=0, zorder=3)
            if category != 0 and np.linalg.norm(weakest['vector'][:3]) > 0.5:
                d = rot @ weakest['vector'][:2]
                d = d / max(np.linalg.norm(d), 1e-9) * 5.0
                for sign in (1, -1):
                    ax.add_patch(FancyArrowPatch(
                        (here[0], here[1]), (here[0] + sign * d[0], here[1] + sign * d[1]),
                        arrowstyle='-|>', mutation_scale=18, lw=2.5,
                        color=CATEGORY_COLORS[category], zorder=6))
            label = {0: 'WELL-CONDITIONED: every direction observed',
                     1: f'DEGENERATE along {axis_name} ({share:.0%} of the weakest eigenvector)',
                     2: 'NON-OBSERVABLE subspace'}[category]
            status_color = CATEGORY_COLORS[category]
        else:
            label, status_color = 'no ICP solve for this scan', INK_2
        ax.scatter([here[0]], [here[1]], s=90, color=INK, zorder=5,
                   edgecolors='white', linewidths=2)
        ax.set_xlim(*xlim)
        ax.set_ylim(*ylim)
        ax.set_aspect('equal')
        ax.set_xlabel('along the walk [m]')
        ax.set_ylabel('[m]')
        ax.text(0.0, 1.035, label, transform=ax.transAxes, fontsize=13, weight='bold',
                color=status_color)
        gate = frame['translation'] if translation else frame
        if gate['confirmed']:
            confirm = f'confirmed weak axis ({gate["consecutive"]} scans in a row)'
        elif gate['consecutive'] > 0:
            confirm = f'candidate weak axis ({gate["consecutive"]}/{CONFIRM_SCANS} scans)'
        else:
            confirm = 'no weak axis to confirm'
        ax.text(1.0, 1.035, confirm, transform=ax.transAxes, ha='right', fontsize=12,
                color=INK if gate['confirmed'] else INK_2,
                weight='bold' if gate['confirmed'] else 'normal')
        ax.text(0.995, 0.04, 'scan: darker = constrains the weakest direction more;'
                '  grey: map so far', transform=ax.transAxes, ha='right', fontsize=9,
                color=INK_2)

        bx = fig.add_subplot(grid[1, 0])
        if translation:
            draw_translation_bars(bx, odom['covariance'][k] if available[k] else None)
        elif frame['available']:
            contribs = [max(d['contrib'], 1e-12) for d in frame['directions']]
            colors = [CATEGORY_COLORS[d['category']] for d in frame['directions']]
            labels = []
            for d in frame['directions']:
                name, s = dominant_axis(d['vector'])
                labels.append(f'{name}\n{s:.0%}')
            bars = bx.bar(range(6), contribs, color=colors, width=0.7, bottom=1e-12)
            for bar in bars:
                bar.set_edgecolor('white')
                bar.set_linewidth(2)
            bx.set_xticks(range(6))
            bx.set_xticklabels(labels, fontsize=9)
        else:
            bx.set_xticks([])
        if not translation:
            bx.axhline(WELL_CONDITIONED_RATIO, color=INK, lw=1.2, ls='--')
            bx.text(5.45, WELL_CONDITIONED_RATIO * 1.8, threshold_text, ha='right',
                    fontsize=9, color=INK,
                    bbox={'facecolor': 'white', 'edgecolor': 'none', 'pad': 1.0}, zorder=4)
            bx.set_xlim(-0.6, 5.6)
            bx.set_yscale('log')
            bx.set_ylim(1e-9, 1e2)
            bx.set_yticks([1e-8, 1e-6, 1e-4, 1e-2, 1])
            bx.set_ylabel('eigenvalue / trace(H)')
            bx.set_title('Eigen-directions of H, weakest first (dominant axis, share)',
                         fontsize=11, color=INK, loc='left')
        bx.grid(axis='y', color=GRID, lw=0.8)
        bx.set_axisbelow(True)
        for spine in ('top', 'right'):
            bx.spines[spine].set_visible(False)
        for c, name in enumerate(CATEGORY_NAMES[:2] if translation else CATEGORY_NAMES):
            if translation:
                name = ['observed', 'weak'][c]
            bx.text(0.02 + 0.33 * c, 0.97, '■', transform=bx.transAxes,
                    color=CATEGORY_COLORS[c], fontsize=11, va='top')
            bx.text(0.06 + 0.33 * c, 0.97, name, transform=bx.transAxes,
                    color=INK_2, fontsize=9, va='top')

        tx = fig.add_subplot(grid[1, 1])
        start = None
        for i in range(k + 2):
            on = i <= k and confirmed[i]
            if on and start is None:
                start = i
            if not on and start is not None:
                tx.axvspan(times[start] - 0.05, times[i - 1] + 0.05, color='#dc3c3d',
                           alpha=0.10, lw=0)
                start = None
        if other is not None:
            tx.plot(times[:k + 1], other[:k + 1], color='#9c9c9c', lw=1.2, ls=(0, (3, 2)))
            tx.text(0.99, 0.04, "dashed: RKO-LIO's own covariance (point-to-point ICP)",
                    transform=tx.transAxes, ha='right', fontsize=9, color=INK_2)
        tx.plot(times, min_contrib, color=GRID, lw=1.5)
        tx.plot(times[:k + 1], min_contrib[:k + 1], color=LINE, lw=1.5)
        if available[k]:
            tx.scatter([times[k]], [min_contrib[k]], s=60, color=LINE, zorder=5,
                       edgecolors='white', linewidths=2)
        tx.axhline(threshold, color=INK, lw=1.2, ls='--')
        tx.set_yscale('log')
        tx.set_ylim(*((3e-3, 0.5) if translation else (1e-8, 1e-2)))
        tx.set_xlim(times[0] - 1, times[-1] + 1)
        tx.set_xlabel('time [s]')
        tx.set_ylabel('weakest translation info / trace(H_tt)' if translation
                      else 'weakest eigenvalue / trace(H)')
        tx.set_title('Weakest direction over the walk (shaded: confirmed weak axis)',
                     fontsize=11, color=INK, loc='left')
        tx.grid(axis='y', color=GRID, lw=0.8)
        tx.set_axisbelow(True)
        for spine in ('top', 'right'):
            tx.spines[spine].set_visible(False)

        fig.savefig(frame_dir / f'frame_{rendered:04d}.png', facecolor='white')
        plt.close(fig)
        rendered += 1
    return frame_dir


def draw_translation_bars(bx, covariance):
    """Bar panel of the translation metric: the three directions, weakest first."""
    if covariance is None:
        bx.set_xticks([])
    else:
        values, vectors = translation_spectrum(covariance)
        colors = [CATEGORY_COLORS[1 if v < TRANSLATION_WEAK_RATIO else 0] for v in values]
        labels = []
        for i in range(3):
            shares = vectors[:, i] ** 2
            labels.append(f'{"xyz"[int(np.argmax(shares))]}\n{shares.max():.0%}')
        bars = bx.bar(range(3), np.maximum(values, 1e-6), color=colors, width=0.6)
        for bar in bars:
            bar.set_edgecolor('white')
            bar.set_linewidth(2)
        bx.set_xticks(range(3))
        bx.set_xticklabels(labels, fontsize=9)
    bx.axhline(TRANSLATION_WEAK_RATIO, color=INK, lw=1.2, ls='--')
    bx.text(2.45, TRANSLATION_WEAK_RATIO * 1.15, 'threshold 0.06', ha='right', fontsize=9,
            color=INK, bbox={'facecolor': 'white', 'edgecolor': 'none', 'pad': 1.0}, zorder=4)
    bx.set_xlim(-0.6, 2.6)
    bx.set_ylim(0, 1.0)
    bx.set_ylabel('information / trace(H_tt)')
    bx.set_title('Translation directions after marginalizing rotation, weakest first',
                 fontsize=11, color=INK, loc='left')


def encode(frame_dir, out_dir, fps, name, colors):
    """MP4 (H.264) and a palette-optimized GIF from the frames."""
    ffmpeg = shutil.which('ffmpeg')
    if ffmpeg is None:
        print('ffmpeg not found; frames are in', frame_dir)
        return
    pattern = str(frame_dir / 'frame_%04d.png')
    subprocess.run([ffmpeg, '-y', '-loglevel', 'error', '-framerate', str(fps), '-i', pattern,
                    '-c:v', 'libx264', '-pix_fmt', 'yuv420p', '-crf', '22',
                    str(out_dir / f'{name}.mp4')], check=True)
    subprocess.run([ffmpeg, '-y', '-loglevel', 'error', '-framerate', str(fps), '-i', pattern,
                    '-vf', f'scale=960:-1:flags=lanczos,split[a][b];[a]palettegen='
                    f'max_colors={colors}:stats_mode=diff[p];[b][p]paletteuse=dither=none'
                    ':diff_mode=rectangle',
                    str(out_dir / f'{name}.gif')], check=True)


def summarize_translation(odom, frames):
    """Print the translation metric: one line per confirmed span, and the totals."""
    times = (odom['time_ns'] - odom['time_ns'][0]) * 1e-9
    t = [f['translation'] for f in frames]
    valid = [x for x in t if x['valid']]
    conf = [x['confirmed'] for x in t]
    print(f'{len(frames)} scans, {len(valid)} with translation observability, '
          f'{sum(x["weak"] for x in valid)} translation-weak, {sum(conf)} confirmed')
    k = 0
    while k < len(t):
        if conf[k]:
            j = k
            while j + 1 < len(t) and conf[j + 1]:
                j += 1
            axes = sorted({'xyz'[int(np.argmax(np.abs(t[i]['direction'])))]
                           for i in range(k, j + 1)})
            print(f'  confirmed {times[k]:6.1f} .. {times[j]:6.1f} s ({j - k + 1} scans), '
                  f'axes {axes}')
            k = j + 1
        else:
            k += 1
    ratios = np.array([x['ratio'] for x in valid])
    print(f'  weakest translation ratio {ratios.min():.3e} .. {ratios.max():.3e}, '
          f'median {np.median(ratios):.3e}')


def summarize(odom, frames):
    """One line per span of confirmed weak axis, and the totals."""
    times = (odom['time_ns'] - odom['time_ns'][0]) * 1e-9
    n = len(frames)
    available = sum(f['available'] for f in frames)
    weak = sum(f['available'] and f['directions'][0]['category'] != 0 for f in frames)
    conf = [f['confirmed'] for f in frames]
    print(f'{n} scans, {available} with diagnostics, {weak} with a weak direction, '
          f'{sum(conf)} confirmed')
    k = 0
    while k < n:
        if conf[k]:
            j = k
            while j + 1 < n and conf[j + 1]:
                j += 1
            axes = {dominant_axis(frames[i]['directions'][0]['vector'])[0]
                    for i in range(k, j + 1)}
            print(f'  confirmed {times[k]:6.1f} .. {times[j]:6.1f} s ({j - k + 1} scans), '
                  f'axes {sorted(axes)}')
            k = j + 1
        else:
            k += 1
    contribs = np.array([f['directions'][0]['contrib'] for f in frames if f['available']])
    print(f'  weakest share {contribs.min():.2e} .. {contribs.max():.2e}, '
          f'median {np.median(contribs):.2e}')


def main(argv=None):
    """Run the odometry (or reuse its cache), the detector, render and encode."""
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('--bag', required=True, help='ROS 1 bag or rosbag2 directory')
    parser.add_argument('--tool', required=True, help='built localizability_frames binary')
    parser.add_argument('--out', required=True, help='output directory')
    parser.add_argument('--params', default=str(DEFAULT_PARAMS), help='RKO-LIO parameters')
    parser.add_argument('--rko-param', action='append', default=[], metavar='NAME=VALUE',
                        help='RKO-LIO parameter on top of --params, e.g. '
                        'point_to_plane_diagnostics=true (repeatable)')
    parser.add_argument('--lidar-topic', default='/hesai/pandar')
    parser.add_argument('--imu-topic', default='/alphasense/imu')
    parser.add_argument('--voxel', type=float, default=0.15,
                        help='voxel size of the cached deskewed scans [m]')
    parser.add_argument('--stride', type=int, default=3, help='render every Nth scan')
    parser.add_argument('--fps', type=int, default=10)
    parser.add_argument('--gif-colors', type=int, default=64)
    parser.add_argument('--name', default='degeneracy_eigen_real_exp07')
    parser.add_argument('--title-note', default=(
        'HILTI 2022 exp07 long corridor, PandarXT-32. Point-to-plane H of each scan against '
        'the local map, classified by graph_based_slam'))
    parser.add_argument('--source', choices=['plane', 'covariance'], default='plane',
                        help='Hessian to classify: point-to-plane against the local map, or '
                        "the inverse of RKO-LIO's pose covariance")
    parser.add_argument('--compare-covariance', action='store_true',
                        help='also draw the covariance-source curve on the timeline')
    parser.add_argument('--metric', choices=['translation', 'full'], default=None,
                        help='translation (default with --source covariance): '
                        'rotation-marginalized translation observability, meaningful with '
                        'RKO-LIO point_to_plane_diagnostics; full (default with --source plane): '
                        'the six-direction lambda / trace(H) classification')
    parser.add_argument('--summary-only', action='store_true')
    args = parser.parse_args(argv)
    if args.metric is None:
        args.metric = 'translation' if args.source == 'covariance' else 'full'
    if args.metric == 'translation' and args.source != 'covariance':
        parser.error('--metric translation needs --source covariance')
    out_dir = Path(args.out)
    out_dir.mkdir(parents=True, exist_ok=True)
    cache = out_dir / 'odometry.npz'
    if not cache.exists():
        run_odometry(args.bag, args.params, args.lidar_topic, args.imu_topic, args.voxel, cache,
                     args.rko_param)
    odom = load_odometry(cache)
    frames = run_detector(args.tool, odom, out_dir, args.source)
    if len(frames) != len(odom['time_ns']):
        raise RuntimeError(f'{len(frames)} detector rows for {len(odom["time_ns"])} scans')
    summarize(odom, frames)
    if args.metric == 'translation':
        summarize_translation(odom, frames)
    if args.summary_only:
        return 0
    compare = None
    if args.compare_covariance and args.source == 'plane':
        compare = run_detector(args.tool, odom, out_dir / 'covariance', 'covariance')
    frame_dir = render(out_dir, odom, frames, args.stride, args.title_note, compare, args.metric)
    encode(frame_dir, out_dir, args.fps, args.name, args.gif_colors)
    return 0


if __name__ == '__main__':
    sys.exit(main())
