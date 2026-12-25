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

r"""Render the per-scan covariance estimation video on a real rosbag (HILTI 2022 exp07).

RKO-LIO (the repository's fork) with ``point_to_plane_diagnostics=true`` fills each scan's
pose covariance from the final point-to-plane ICP Hessian, ``Sigma = H^-1``, on world-aligned
axes about the sensor. This video draws the translation block of that covariance as a 1-sigma
ellipse (top view) at every pose of the walk through the 100 m corridor:

* in the open hall the ellipse is small and nearly round;
* in the corridor it stretches along the corridor axis, the direction that walls, floor and
  ceiling do not constrain, and its long axis follows the walking direction;
* the right panel shows the ellipse of the current scan, its axis ratio over time and the
  scans the translation-observability check confirmed as degenerate (shaded red).

The scale is relative: the Hessian is not divided by a measurement noise variance, so the
ellipses compare scans with each other, not with metres of error.

Input is the cache of ``render_degeneracy_real_demo.py`` (``odometry.npz`` and
``localizability.csv``, run with ``--rko-param point_to_plane_diagnostics=true
--source covariance``)::

    python3 tools/readme_media/covariance_demo/render_covariance_real_demo.py \
      --exp07 /tmp/exp07_demo --out /tmp/covariance_demo
"""

from __future__ import annotations

import argparse
import importlib.util
import shutil
import subprocess
from pathlib import Path

from matplotlib.colors import LinearSegmentedColormap
from matplotlib.patches import Ellipse

import numpy as np

HERE = Path(__file__).resolve().parent


def load_module(path, name):
    """Import a sibling render script by path."""
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


PROMO = load_module(HERE.parent / 'real_data_reel' / 'render_real_data_promo.py', 'promo')
BG, PANEL, TEXT, MUTED = PROMO.BG, PROMO.PANEL, PROMO.TEXT, PROMO.MUTED
CYAN, OK, BAD, WARN = PROMO.CYAN, PROMO.OK, PROMO.BAD, PROMO.WARN
W, H, FPS = PROMO.W, PROMO.H, PROMO.FPS
ease = PROMO.ease
RATIO_CMAP = LinearSegmentedColormap.from_list('ratio', [OK, WARN, BAD])
RATIO_RANGE = [1.3, 3.0]  # axis ratios drawn green and red (--ratio-range)
CURRENT_SCALE = 0.6  # metres of drawn semi-axis per unit sigma, current scan
TRAIL_SCALE = 0.3  # the same for the ellipses left on the map


def horizontal_covariances(data, odom):
    """Each scan's top-view translation covariance in the view frame, and its geometry."""
    cov = np.asarray(odom['covariance'], float).reshape(-1, 6, 6)[:, :2, :2]
    rot = data['rot']
    view = np.einsum('ij,njk,lk->nil', rot, cov, rot)
    values, vectors = np.linalg.eigh(view)
    sigma = np.sqrt(np.maximum(values, 1e-12))  # short, long
    long_axis = vectors[:, :, 1]
    walk = np.zeros_like(long_axis)
    xy = data['xy']
    n = len(xy)
    for i in range(n):
        d = xy[min(i + 10, n - 1)] - xy[max(i - 10, 0)]
        walk[i] = d / (np.linalg.norm(d) + 1e-9)
    moving = np.array([np.linalg.norm(xy[min(i + 10, n - 1)] - xy[max(i - 10, 0)]) > 0.5
                       for i in range(n)])
    angle = np.degrees(np.arccos(np.clip(np.abs(np.sum(long_axis * walk, 1)), 0, 1)))
    return {'sigma': sigma, 'long': long_axis, 'ratio': sigma[:, 1] / sigma[:, 0],
            'angle': angle, 'moving': moving}


def ellipse(center, sigma, long_axis, scale, color, alpha, lw=2.0, fill=0.15):
    """Return a 1-sigma ellipse patch."""
    deg = np.degrees(np.arctan2(long_axis[1], long_axis[0]))
    return Ellipse(center, 2 * scale * sigma[1], 2 * scale * sigma[0], angle=deg,
                   fc=(*_rgb(color), fill * alpha), ec=(*_rgb(color), alpha), lw=lw)


def _rgb(color):
    if isinstance(color, str):
        color = color.lstrip('#')
        return tuple(int(color[k:k + 2], 16) / 255 for k in (0, 2, 4))
    return tuple(color[:3])


def ratio_color(ratio):
    """Green for a round ellipse, red for one three times longer than wide."""
    lo, hi = RATIO_RANGE
    return RATIO_CMAP(float(np.clip((ratio - lo) / (hi - lo), 0, 1)))


def crop(data, cov, first, last):
    """Keep scans first..last-1 of the loaded run and its covariances."""
    keep = slice(first, last)
    out = dict(data)
    for key in ('ratio', 'valid', 'confirmed', 'tdir', 'positions', 'xy'):
        out[key] = data[key][keep]
    out['scans'] = data['scans'][keep]
    out['times'] = data['times'][keep] - data['times'][first]
    return out, {key: value[keep] for key, value in cov.items()}


def band_points(data, j):
    """Scan j's points within 1.2 m of the sensor height, in the view frame (2D)."""
    pts = data['scans'][j]
    z = data['positions'][j, 2]
    band = pts[(pts[:, 2] > z - 1.2) & (pts[:, 2] < z + 1.2)]
    return (band[:, :2] - data['origin']) @ data['rot'].T


def side_panel(fig, data, cov, i):
    """Right panel: the current ellipse enlarged, its numbers and the axis-ratio timeline."""
    sigma, ratio, long_axis = cov['sigma'][i], cov['ratio'][i], cov['long'][i]
    color = ratio_color(ratio)
    fig.text(0.725, 0.86, 'POSE COVARIANCE  \u03a3 = H\u207b\u00b9', color=MUTED, fontsize=12,
             family='DejaVu Sans Mono', fontweight='bold')
    fig.text(0.725, 0.825, 'this scan, translation, top view (1\u03c3)', color=MUTED,
             fontsize=10)
    ax = fig.add_axes([0.725, 0.43, 0.25, 0.38], facecolor=PANEL)
    lim = 9.0
    for r in (3, 6, 9):
        ax.add_patch(Ellipse((0, 0), 2 * r, 2 * r, fc='none', ec='#243040', lw=1.0))
    ax.add_patch(ellipse((0, 0), sigma, long_axis, 1.0, color, 1.0, lw=3.0, fill=0.25))
    walk = cov['moving'][i]
    if walk:
        d = data['xy'][min(i + 10, len(data['xy']) - 1)] - data['xy'][max(i - 10, 0)]
        d = d / np.linalg.norm(d) * 7.5
        ax.annotate('', xy=(d[0], d[1]), xytext=(0, 0),
                    arrowprops={'arrowstyle': '-|>,head_width=0.4,head_length=0.8',
                                'color': TEXT, 'lw': 1.8, 'alpha': 0.7})
        ax.text(d[0] * 1.08, d[1] * 1.08 + 0.4, 'motion', color=TEXT, fontsize=9, ha='center',
                alpha=0.8)
    ax.plot(0, 0, 'o', color='white', ms=5)
    ax.set_xlim(-lim, lim)
    ax.set_ylim(-lim, lim)
    ax.set_aspect('equal')
    ax.axis('off')
    fig.text(0.725, 0.395, f'long : short  {ratio:4.1f} : 1', color=color, fontsize=17,
             fontweight='bold', family='DejaVu Sans Mono')
    if walk:
        fig.text(0.725, 0.355, f'long axis vs motion {cov["angle"][i]:4.0f}\u00b0', color=TEXT,
                 fontsize=12, family='DejaVu Sans Mono')
    else:
        fig.text(0.725, 0.355, 'standing still', color=MUTED, fontsize=12,
                 family='DejaVu Sans Mono')
    tx = fig.add_axes([0.725, 0.07, 0.25, 0.21], facecolor=PANEL)
    times, confirmed = data['times'], data['confirmed']
    n = len(times)
    sel = np.arange(n) <= i
    tx.fill_between(times, 0, 10, where=confirmed & sel, color=BAD, alpha=0.25, lw=0)
    tx.plot(times[1:i + 1], cov['ratio'][1:i + 1], color=CYAN, lw=1.3)
    tx.plot(times[i], ratio, 'o', color=color, ms=6)
    tx.set_xlim(0, times[-1])
    tx.set_ylim(1, max(2.0, 1.1 * float(cov['ratio'][1:].max())))
    tx.set_title('long : short over time', color=TEXT, fontsize=11, loc='left')
    lo, hi = RATIO_RANGE
    fig.text(0.725, 0.015, f'colour: green {lo:g} : 1  \u2192  red {hi:g} : 1', color=MUTED,
             fontsize=9, family='DejaVu Sans Mono')
    tx.text(0.98, 0.88, 'red: degeneracy confirmed', transform=tx.transAxes, color=BAD,
            fontsize=9, ha='right', bbox={'fc': PANEL, 'ec': 'none', 'pad': 1.5})
    tx.tick_params(colors=MUTED, labelsize=8)
    for spine in tx.spines.values():
        spine.set_color('#243040')


def walk_frames(frames, data, cov, stride=6, label='HILTI 2022 exp07  \u00b7  handheld '
                'PandarXT-32  \u00b7  real recording', view=18.0, cell=0.1, trail_every=25,
                intro=True, chapter=None, intro_sub='on a real rosbag'):
    """Follow the sensor with the ellipse of every scan; leave every trail_every-th on the map."""
    scans, xy = data['scans'], data['xy']
    n = len(scans)
    zoom = view / 18.0
    lo = xy.min(0) - 1.5 * view
    hi = xy.max(0) + 1.5 * view
    nx, ny = int((hi[0] - lo[0]) / cell) + 1, int((hi[1] - lo[1]) / cell) + 1
    counts = np.zeros((ny, nx), np.float32)
    added = 0
    steps = list(range(1, n, stride))
    for f, i in enumerate(steps):
        while added <= i:
            v = band_points(data, added)
            ix = ((v[:, 0] - lo[0]) / cell).astype(int)
            iy = ((v[:, 1] - lo[1]) / cell).astype(int)
            ok = (ix >= 0) & (ix < nx) & (iy >= 0) & (iy < ny)
            np.add.at(counts, (iy[ok], ix[ok]), 1.0)
            added += 1
        fig = frames.new()
        ax = fig.add_axes([0, 0, 0.70, 1], facecolor=BG)
        ax.imshow(np.log1p(counts), origin='lower', extent=(lo[0], hi[0], lo[1], hi[1]),
                  cmap=PROMO.MAP_CMAP, vmin=0, vmax=5.0, interpolation='bilinear')
        cur = band_points(data, i)
        ax.scatter(cur[:, 0], cur[:, 1], s=3, c=CYAN, lw=0, alpha=0.7)
        ax.plot(xy[:i + 1, 0], xy[:i + 1, 1], color='#d9e2ea', lw=1.6, alpha=0.7)
        for k in range(trail_every, i, trail_every):
            ax.add_patch(ellipse(xy[k], cov['sigma'][k], cov['long'][k], TRAIL_SCALE * zoom,
                                 ratio_color(cov['ratio'][k]), 0.75, lw=1.4, fill=0.2))
        pulse = 0.85 + 0.15 * np.cos(f * 0.5)
        ax.add_patch(ellipse(xy[i], cov['sigma'][i], cov['long'][i], CURRENT_SCALE * zoom,
                             ratio_color(cov['ratio'][i]), pulse, lw=3.0, fill=0.25))
        ax.plot(*xy[i], 'o', ms=8, color='white')
        half = view
        aspect = H / (W * 0.70)
        ax.set_xlim(xy[i, 0] - half * 0.85, xy[i, 0] + half * 1.15)
        ax.set_ylim(xy[i, 1] - half * aspect, xy[i, 1] + half * aspect)
        ax.axis('off')
        side_panel(fig, data, cov, i)
        if chapter:
            PROMO.chapter_tag(fig, *chapter, ease(f / 5))
        fade = 1 - ease((f - 30) / 8) if intro else 0.0
        if fade > 0:
            fig.text(0.035, 0.2, 'COVARIANCE ESTIMATION', color=TEXT, fontsize=38,
                     fontweight='bold', alpha=fade)
            fig.text(0.035, 0.13, intro_sub, color=CYAN, fontsize=26,
                     fontweight='bold', alpha=fade)
            fig.text(0.035, 0.08, 'per-scan pose uncertainty from the ICP Hessian',
                     color=MUTED, fontsize=13, alpha=fade)
        if not chapter:
            fig.text(0.035, 0.93, label, color=MUTED, fontsize=12, family='DejaVu Sans Mono')
        fig.text(0.035, 0.035, f't = {data["times"][i]:5.1f} s   \u00b7   1\u03c3 ellipses, '
                 'relative scale', color=MUTED, fontsize=11, family='DejaVu Sans Mono')
        frames.save(fig)


def closing(frames, data, cov, seconds=6.0):
    """Draw the closing card with the numbers of the whole walk."""
    confirmed, moving = data['confirmed'], cov['moving']
    flagged = confirmed & moving
    others = ~confirmed & moving
    r_other = np.median(cov['ratio'][others])
    title = 'The ICP knows which way it is unsure'
    if flagged.any():
        lines = [
            (f'{np.median(cov["ratio"][flagged]):.1f} : 1',
             'ellipse shape where degeneracy was confirmed', BAD),
            (f'{r_other:.1f} : 1', 'everywhere else', OK),
            (f'{np.median(cov["angle"][flagged]):.0f}\u00b0',
             'median angle between the long axis and the motion', CYAN),
        ]
    else:
        title = 'Here the ICP is sure in every direction'
        lines = [
            (f'{r_other:.1f} : 1', 'median ellipse shape: nearly round', OK),
            (f'{np.median(cov["angle"][moving]):.0f}\u00b0',
             'median angle between the long axis and the motion', CYAN),
            ('0', f'of {len(confirmed):,} scans flagged degenerate', OK),
        ]
    for f in range(int(seconds * FPS)):
        fig = frames.new()
        a = ease(f / 6)
        fig.text(0.08, 0.80, title, color=TEXT, fontsize=30,
                 fontweight='bold', alpha=a)
        for k, (value, label, color) in enumerate(lines):
            b = ease((f - 6 - 5 * k) / 6)
            y = 0.62 - 0.13 * k
            fig.text(0.08, y, value, color=color, fontsize=34, fontweight='bold', alpha=b,
                     family='DejaVu Sans Mono')
            fig.text(0.33, y + 0.01, label, color=TEXT, fontsize=17, alpha=b)
        c = ease((f - 25) / 8)
        fig.text(0.08, 0.17, '\u03a3 = H\u207b\u00b9 from the point-to-plane residuals, every '
                 'scan; the backend can weaken odometry edges along that axis (opt-in)',
                 color=MUTED, fontsize=13, alpha=c)
        fig.text(0.08, 0.11, 'lidarslam-ros2  \u00b7  RKO-LIO fork (point_to_plane_diagnostics)',
                 color=MUTED, fontsize=13, alpha=c)
        frames.save(fig)


def load_run(directory, scans=None):
    """Load a render_degeneracy_real_demo.py output directory, optionally cropped to FIRST:LAST."""
    data = PROMO.load_exp07(directory)
    data['origin'] = data['positions'][0, :2]
    odom = PROMO.DEGEN.load_odometry(directory / 'odometry.npz')
    cov = horizontal_covariances(data, odom)
    del odom
    if scans:
        first, last = (int(v) for v in scans.split(':'))
        data, cov = crop(data, cov, first, last)
    return data, cov


def main(argv=None):
    """Render the frames and encode an MP4 and a GIF of its opening."""
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('--exp07', required=True, type=Path,
                        help='render_degeneracy_real_demo.py --out directory (with diagnostics)')
    parser.add_argument('--out', required=True, type=Path)
    parser.add_argument('--stride', type=int, default=6, help='scans per frame')
    parser.add_argument('--label', default=None, help='top-left recording label')
    parser.add_argument('--scans', default=None, metavar='FIRST:LAST',
                        help='render only these scans (the closing numbers use them too)')
    parser.add_argument('--view', type=float, default=18.0,
                        help='half width of the followed view in metres')
    parser.add_argument('--cell', type=float, default=0.1, help='map cell size in metres')
    parser.add_argument('--trail-every', type=int, default=25,
                        help='scans between ellipses left on the map')
    parser.add_argument('--ratio-range', default='1.3:3.0', metavar='GREEN:RED',
                        help='axis ratios drawn green and red')
    parser.add_argument('--gif-start', type=int, default=60, help='first frame of the GIF')
    args = parser.parse_args(argv)
    args.out.mkdir(parents=True, exist_ok=True)
    frames = PROMO.Frames(args.out / 'frames')
    RATIO_RANGE[:] = [float(v) for v in args.ratio_range.split(':')]
    data, cov = load_run(args.exp07, args.scans)
    walk_frames(frames, data, cov, args.stride, view=args.view, cell=args.cell,
                trail_every=args.trail_every,
                **({'label': args.label} if args.label else {}))
    closing(frames, data, cov)
    ffmpeg = shutil.which('ffmpeg')
    pattern = str(frames.dir / 'frame_%04d.png')
    mp4 = args.out / 'covariance_estimation_real.mp4'
    subprocess.run([ffmpeg, '-y', '-loglevel', 'error', '-framerate', str(FPS), '-i', pattern,
                    '-c:v', 'libx264', '-pix_fmt', 'yuv420p', '-crf', '26', str(mp4)],
                   check=True)
    subprocess.run([ffmpeg, '-y', '-loglevel', 'error', '-framerate', str(FPS),
                    '-start_number', str(args.gif_start), '-i', pattern, '-frames:v', '50', '-vf',
                    'fps=6,scale=640:-1:flags=lanczos,split[a][b];'
                    '[a]palettegen=max_colors=48[p];[b][p]paletteuse=dither=none',
                    str(args.out / 'covariance_estimation_real.gif')], check=True)
    print('wrote', mp4, frames.count, 'frames')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
