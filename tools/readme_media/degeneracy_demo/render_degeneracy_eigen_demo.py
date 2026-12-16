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

r"""Render the eigenvalue-based degeneracy detection demo video.

A simulated 32-beam LiDAR drives from a furnished room through a 70 m
featureless corridor into a second room. Every scan becomes point-to-plane
correspondences; ``localizability_frames`` (built from
``localizability_frames.cpp`` next to this script) runs the backend's own
headers on them, frame by frame:

* ``synthetic_degeneracy_fixtures.hpp``: the 6x6 Gauss-Newton Hessian ``H``,
* ``localizability_analysis.hpp``: eigen-decomposition of ``H``, each
  direction's share of ``trace(H)`` and its class (well-conditioned /
  degenerate / non-observable, thresholds calibrated on HILTI 2022),
* ``persistent_weak_direction.hpp``: the gate that confirms one weak
  translation axis only after it persists for 3 scans.

The scene, the scans and the normal noise are simulated; every number on
screen comes from those headers. Reproduce::

    g++ -std=c++14 -O2 -Iros/graph_based_slam/include -I/usr/include/eigen3 \
      tools/readme_media/degeneracy_demo/localizability_frames.cpp -o /tmp/localizability_frames
    python3 tools/readme_media/degeneracy_demo/render_degeneracy_eigen_demo.py \
      --tool /tmp/localizability_frames --out /tmp/degeneracy_demo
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
# Status colours (dataviz reference palette): good / critical / serious.
CATEGORY_COLORS = ['#0aac23', '#dc3c3d', '#f18a59']
INK = '#191919'
INK_2 = '#666666'
GRID = '#e7e7e7'
AXIS = '#c2c2c2'
WALL = '#9c9c9c'
WELL_CONDITIONED_RATIO = 1.5e-5  # LocalizabilityThresholds::well_conditioned_ratio

SENSOR_Z = 1.0
CEILING = 3.0
CORRIDOR_HALF_WIDTH = 1.2
CORRIDOR_END = 68.0  # the corridor runs x = -2 .. CORRIDOR_END
ROOM_B_END = CORRIDOR_END + 12.0


def _rect(axis, value, normal_sign, lo, hi):
    """Axis-aligned rectangle: coordinate ``axis`` == value, bounds on the other two axes."""
    return (axis, value, normal_sign, np.array(lo, float), np.array(hi, float))


def build_scene():
    """Return the patches (rectangles) and the 2D outline segments of the scene."""
    w = CORRIDOR_HALF_WIDTH
    patches = []
    # (x0, x1, y0, y1) of the free-space parts with a floor and a ceiling.
    parts = [(-14, -2, -6, 6), (-2, CORRIDOR_END, -w, w), (CORRIDOR_END, ROOM_B_END, -6, 6)]
    for x0, x1, y0, y1 in parts:
        patches.append(_rect(2, 0.0, +1, (x0, y0), (x1, y1)))
        patches.append(_rect(2, CEILING, -1, (x0, y0), (x1, y1)))
    walls = [
        # Room A.
        _rect(0, -14.0, +1, (-6, 0), (6, CEILING)),
        _rect(1, -6.0, +1, (-14, 0), (-2, CEILING)),
        _rect(1, 6.0, -1, (-14, 0), (-2, CEILING)),
        _rect(0, -2.0, -1, (-6, 0), (-w, CEILING)),
        _rect(0, -2.0, -1, (w, 0), (6, CEILING)),
        # Corridor.
        _rect(1, -w, +1, (-2, 0), (CORRIDOR_END, CEILING)),
        _rect(1, w, -1, (-2, 0), (CORRIDOR_END, CEILING)),
        # Room B.
        _rect(0, CORRIDOR_END, +1, (-6, 0), (-w, CEILING)),
        _rect(0, CORRIDOR_END, +1, (w, 0), (6, CEILING)),
        _rect(0, ROOM_B_END, -1, (-6, 0), (6, CEILING)),
        _rect(1, -6.0, +1, (CORRIDOR_END, 0), (ROOM_B_END, CEILING)),
        _rect(1, 6.0, -1, (CORRIDOR_END, 0), (ROOM_B_END, CEILING)),
    ]
    patches += walls
    boxes = [(-11, -9, 2, 4, 1.5), (-8, -6.5, -5, -3, 2.0), (-5, -3.5, 3, 5, 1.0),
             (71, 73, -4, -2, 1.0), (75, 77.5, 2, 5, 2.5), (77, 78.5, -5, -3.5, 1.5)]
    for x0, x1, y0, y1, h in boxes:
        patches += [
            _rect(0, x0, -1, (y0, 0), (y1, h)), _rect(0, x1, +1, (y0, 0), (y1, h)),
            _rect(1, y0, -1, (x0, 0), (x1, h)), _rect(1, y1, +1, (x0, 0), (x1, h)),
            _rect(2, h, +1, (x0, y0), (x1, y1)),
        ]
    segments = []
    for axis, value, _, lo, hi in walls:
        if axis == 0:
            segments.append(((value, lo[0]), (value, hi[0])))
        else:
            segments.append(((lo[0], value), (hi[0], value)))
    for x0, x1, y0, y1, _ in boxes:
        segments += [((x0, y0), (x1, y0)), ((x1, y0), (x1, y1)),
                     ((x1, y1), (x0, y1)), ((x0, y1), (x0, y0))]
    return patches, segments


def lidar_rays(beams=32, columns=720):
    """Return the unit ray directions of a 32-beam, +/-25 degree spinning LiDAR."""
    elevation = np.radians(np.linspace(-25.0, 25.0, beams))
    azimuth = np.radians(np.arange(columns) * 360.0 / columns)
    el, az = np.meshgrid(elevation, azimuth, indexing='ij')
    return np.stack([np.cos(el) * np.cos(az), np.cos(el) * np.sin(az), np.sin(el)],
                    axis=-1).reshape(-1, 3)


def raycast(origin, rays, patches, max_range=30.0):
    """Return hit points and the normals of the patches they hit."""
    best = np.full(len(rays), np.inf)
    normals = np.zeros_like(rays)
    for axis, value, sign, lo, hi in patches:
        other = [a for a in range(3) if a != axis]
        with np.errstate(divide='ignore', invalid='ignore'):
            t = (value - origin[axis]) / rays[:, axis]
            hit = origin + t[:, None] * rays
        ok = (t > 1e-6) & (t < best) & (t <= max_range)
        ok &= (hit[:, other[0]] >= lo[0]) & (hit[:, other[0]] <= hi[0])
        ok &= (hit[:, other[1]] >= lo[1]) & (hit[:, other[1]] <= hi[1])
        best[ok] = t[ok]
        normal = np.zeros(3)
        normal[axis] = sign
        normals[ok] = normal
    valid = np.isfinite(best)
    return origin + best[valid, None] * rays[valid], normals[valid]


def simulate(out_dir, step, seed, normal_noise=0.005):
    """Write the correspondences file; return the sensor positions and per-frame scans."""
    rng = np.random.default_rng(seed)
    patches, segments = build_scene()
    rays = lidar_rays()
    path_x = np.arange(-10.0, ROOM_B_END - 4.0 + 1e-9, step)
    positions = [np.array([x, 0.0, SENSOR_Z]) for x in path_x]
    scans = []
    with open(out_dir / 'correspondences.txt', 'w', encoding='utf-8') as out:
        for frame, origin in enumerate(positions):
            points, normals = raycast(origin, rays, patches)
            keep = rng.choice(len(points), min(2500, len(points)), replace=False)
            points, normals = points[keep] - origin, normals[keep]
            # Estimated normals are never exact: tilt them by ~0.3 degree.
            noisy = normals + rng.normal(0.0, normal_noise, normals.shape)
            noisy /= np.linalg.norm(noisy, axis=1, keepdims=True)
            offsets = rng.normal(0.0, 0.01, len(points))
            points = points + offsets[:, None] * noisy
            for p, n, o in zip(points, noisy, offsets):
                out.write(f'{frame} {p[0]:.5f} {p[1]:.5f} {p[2]:.5f} '
                          f'{n[0]:.6f} {n[1]:.6f} {n[2]:.6f} {o:.5f}\n')
            scans.append((points, noisy))
    return positions, scans, segments


def run_tool(tool, out_dir):
    """Run localizability_frames on the correspondences; return its rows."""
    with open(out_dir / 'correspondences.txt', 'rb') as stdin:
        result = subprocess.run([str(tool)], stdin=stdin, capture_output=True, check=True)
    (out_dir / 'localizability.csv').write_bytes(result.stdout)
    rows = list(csv.DictReader(result.stdout.decode().splitlines()))
    frames = []
    for row in rows:
        directions = []
        for i in range(6):
            vector = np.array([float(row[f'v{i}_{k}']) for k in range(6)])
            directions.append({
                'lambda': float(row[f'lambda{i}']),
                'contrib': float(row[f'contrib{i}']),
                'category': int(row[f'category{i}']),
                'vector': vector,
            })
        frames.append({'directions': directions,
                       'consecutive': int(row['consecutive']),
                       'confirmed': row['confirmed'] == '1'})
    return frames


def dominant_axis(vector):
    """Name and share (squared) of the largest component of a twist-space eigenvector."""
    shares = vector ** 2 / max(float(vector @ vector), 1e-300)
    k = int(np.argmax(shares))
    return AXES[k], float(shares[k])


def render(out_dir, positions, scans, segments, frames, fps):
    """Draw one PNG per frame."""
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.patches import FancyArrowPatch

    plt.rcParams.update({'font.family': 'DejaVu Sans', 'font.size': 11,
                         'axes.edgecolor': AXIS, 'axes.labelcolor': INK_2,
                         'xtick.color': INK_2, 'ytick.color': INK_2})
    xs = np.array([p[0] for p in positions])
    min_contrib = np.array([max(f['directions'][0]['contrib'], 1e-12) for f in frames])
    confirmed = np.array([f['confirmed'] for f in frames])
    frame_dir = out_dir / 'frames'
    frame_dir.mkdir(exist_ok=True)
    cmap = matplotlib.colormaps['Blues']

    for k, (origin, (points, normals), frame) in enumerate(zip(positions, scans, frames)):
        fig = plt.figure(figsize=(12.8, 7.2), dpi=100, facecolor='white')
        grid = fig.add_gridspec(2, 2, height_ratios=[1.0, 1.15], width_ratios=[1, 1.25],
                                left=0.06, right=0.98, top=0.88, bottom=0.08,
                                hspace=0.42, wspace=0.22)
        weakest = frame['directions'][0]
        category = weakest['category']
        axis_name, share = dominant_axis(weakest['vector'])

        fig.text(0.06, 0.955, 'Eigenvalue-based degeneracy detection', fontsize=18,
                 color=INK, weight='bold')
        fig.text(0.06, 0.915,
                 'Point-to-plane Hessian H of each scan, eigen-decomposed by graph_based_slam '
                 'localizability_analysis.hpp  (simulated 32-beam LiDAR)',
                 fontsize=11, color=INK_2)

        # Top: the scene from above, the scan, and the weakest direction.
        ax = fig.add_subplot(grid[0, :])
        for (x0, y0), (x1, y1) in segments:
            ax.plot([x0, x1], [y0, y1], color=WALL, lw=2, solid_capstyle='round', zorder=1)
        ax.plot(xs[:k + 1], np.zeros(k + 1), color=INK_2, lw=2, zorder=2)
        # Each point's share of its Jacobian along the weakest eigenvector:
        # how much that point constrains the direction H is weakest in.
        jac = np.hstack([normals, np.cross(points, normals)])
        along = np.abs(jac @ weakest['vector']) / np.linalg.norm(jac, axis=1)
        world = points + origin
        walls_only = (world[:, 2] > 0.2) & (world[:, 2] < CEILING - 0.2)
        order = np.argsort(along[walls_only])
        ax.scatter(world[walls_only][order, 0], world[walls_only][order, 1], s=10,
                   c=cmap(0.3 + 0.7 * np.clip(along[walls_only][order], 0, 1)),
                   linewidths=0, zorder=3)
        ax.scatter([origin[0]], [origin[1]], s=90, color=INK, zorder=5,
                   edgecolors='white', linewidths=2)
        status_color = CATEGORY_COLORS[category]
        if category != 0:
            direction = weakest['vector'][:3]
            if np.linalg.norm(direction) > 0.5:
                d = direction[:2] / max(np.linalg.norm(direction[:2]), 1e-9) * 4.5
                for sign in (1, -1):
                    ax.add_patch(FancyArrowPatch(
                        (origin[0], origin[1]), (origin[0] + sign * d[0], origin[1] + sign * d[1]),
                        arrowstyle='-|>', mutation_scale=18, lw=2.5, color=status_color,
                        zorder=6))
        ax.set_xlim(-15, ROOM_B_END + 1)
        ax.set_ylim(-7, 7)
        ax.set_aspect('equal')
        ax.set_xlabel('x [m]')
        ax.set_yticks([-6, 0, 6])
        ax.grid(False)
        label = {0: 'WELL-CONDITIONED: every direction observed',
                 1: f'DEGENERATE along {axis_name} ({share:.0%} of the weakest eigenvector)',
                 2: 'NON-OBSERVABLE subspace'}[category]
        ax.text(0.0, 1.06, label, transform=ax.transAxes, fontsize=13, weight='bold',
                color=status_color)
        if frame['confirmed']:
            confirm = f'confirmed weak axis ({frame["consecutive"]} scans in a row)'
        elif frame['consecutive'] > 0:
            confirm = f'candidate weak axis ({frame["consecutive"]}/3 scans)'
        else:
            confirm = 'no weak axis to confirm'
        ax.text(1.0, 1.06, confirm, transform=ax.transAxes, ha='right', fontsize=12,
                color=INK if frame['confirmed'] else INK_2,
                weight='bold' if frame['confirmed'] else 'normal')
        ax.text(0.995, 0.04, 'scan points: darker = constrains the weakest direction more',
                transform=ax.transAxes, ha='right', fontsize=9, color=INK_2)

        # Bottom left: the six eigen-directions of this scan.
        bx = fig.add_subplot(grid[1, 0])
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
        bx.axhline(WELL_CONDITIONED_RATIO, color=INK, lw=1.2, ls='--')
        bx.text(5.45, WELL_CONDITIONED_RATIO * 1.8, 'threshold 1.5e-5', ha='right',
                fontsize=9, color=INK,
                bbox={'facecolor': 'white', 'edgecolor': 'none', 'pad': 1.0}, zorder=4)
        bx.set_yscale('log')
        bx.set_ylim(1e-9, 1e2)
        bx.set_yticks([1e-8, 1e-6, 1e-4, 1e-2, 1])
        bx.set_xticks(range(6))
        bx.set_xticklabels(labels, fontsize=9)
        bx.set_ylabel('eigenvalue / trace(H)')
        bx.set_title('Eigen-directions of H, weakest first (dominant axis, share)',
                     fontsize=11, color=INK, loc='left')
        bx.grid(axis='y', color=GRID, lw=0.8)
        bx.set_axisbelow(True)
        for spine in ('top', 'right'):
            bx.spines[spine].set_visible(False)
        for c, name in enumerate(CATEGORY_NAMES):
            bx.text(0.02 + 0.33 * c, 0.97, '\u25a0', transform=bx.transAxes,
                    color=CATEGORY_COLORS[c], fontsize=11, va='top')
            bx.text(0.06 + 0.33 * c, 0.97, name, transform=bx.transAxes,
                    color=INK_2, fontsize=9, va='top')

        # Bottom right: the weakest direction's share along the drive.
        tx = fig.add_subplot(grid[1, 1])
        start = None
        for i in range(k + 2):
            on = i <= k and confirmed[i]
            if on and start is None:
                start = i
            if not on and start is not None:
                tx.axvspan(xs[start] - 0.25, xs[i - 1] + 0.25, color='#dc3c3d', alpha=0.10, lw=0)
                start = None
        tx.plot(xs, min_contrib, color=GRID, lw=2)
        tx.plot(xs[:k + 1], min_contrib[:k + 1], color='#257de0', lw=2)
        tx.scatter([xs[k]], [min_contrib[k]], s=60, color='#257de0', zorder=5,
                   edgecolors='white', linewidths=2)
        tx.axhline(WELL_CONDITIONED_RATIO, color=INK, lw=1.2, ls='--')
        tx.axvspan(-2, CORRIDOR_END, ymin=0.0, ymax=0.03, color=WALL, lw=0)
        tx.text(0.5 * (CORRIDOR_END - 2), 2.2e-9, 'corridor', ha='center', fontsize=9, color=INK_2)
        tx.set_yscale('log')
        tx.set_ylim(1e-9, 1e-2)
        tx.set_xlim(xs[0] - 1, xs[-1] + 1)
        tx.set_xlabel('sensor x [m]')
        tx.set_ylabel('weakest eigenvalue / trace(H)')
        tx.set_title('Weakest direction along the drive (shaded: confirmed weak axis)',
                     fontsize=11, color=INK, loc='left')
        tx.grid(axis='y', color=GRID, lw=0.8)
        tx.set_axisbelow(True)
        for spine in ('top', 'right'):
            tx.spines[spine].set_visible(False)

        fig.savefig(frame_dir / f'frame_{k:04d}.png', facecolor='white')
        plt.close(fig)
    return frame_dir


def encode(frame_dir, out_dir, fps):
    """MP4 (H.264) and a palette-optimized GIF from the frames."""
    ffmpeg = shutil.which('ffmpeg')
    if ffmpeg is None:
        print('ffmpeg not found; frames are in', frame_dir)
        return
    pattern = str(frame_dir / 'frame_%04d.png')
    subprocess.run([ffmpeg, '-y', '-loglevel', 'error', '-framerate', str(fps), '-i', pattern,
                    '-c:v', 'libx264', '-pix_fmt', 'yuv420p', '-crf', '20',
                    str(out_dir / 'degeneracy_eigen_demo.mp4')], check=True)
    subprocess.run([ffmpeg, '-y', '-loglevel', 'error', '-framerate', str(fps), '-i', pattern,
                    '-vf', 'scale=960:-1:flags=lanczos,split[a][b];[a]palettegen=max_colors=64'
                    '[p];[b][p]paletteuse=dither=none',
                    str(out_dir / 'degeneracy_eigen_demo.gif')], check=True)


def main(argv=None):
    """Simulate, analyze, render and encode."""
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('--tool', required=True, help='built localizability_frames binary')
    parser.add_argument('--out', required=True, help='output directory')
    parser.add_argument('--step', type=float, default=0.6, help='metres between scans')
    parser.add_argument('--fps', type=int, default=10)
    parser.add_argument('--seed', type=int, default=3)
    args = parser.parse_args(argv)
    out_dir = Path(args.out)
    out_dir.mkdir(parents=True, exist_ok=True)
    positions, scans, segments = simulate(out_dir, args.step, args.seed)
    frames = run_tool(args.tool, out_dir)
    if len(frames) != len(positions):
        print(f'{len(frames)} analyzed frames for {len(positions)} scans', file=sys.stderr)
        return 1
    frame_dir = render(out_dir, positions, scans, segments, frames, args.fps)
    encode(frame_dir, out_dir, args.fps)
    degenerate = sum(1 for f in frames if f['directions'][0]['category'] == 1)
    confirmed = sum(1 for f in frames if f['confirmed'])
    print(f'{len(frames)} scans: {degenerate} degenerate, {confirmed} confirmed; '
          f'weakest share {min(f["directions"][0]["contrib"] for f in frames):.2e} .. '
          f'{max(f["directions"][0]["contrib"] for f in frames):.2e}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
