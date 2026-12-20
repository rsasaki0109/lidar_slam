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

r"""Render the failure detection demo video: a truck drags LiDAR odometry.

Two runs of the simulated ``alongside`` scenario
(``docs/research/truck-alongside-simulation-2026-12.md``): RKO-LIO as it is,
and with ``sector_reject_disagreement: 0.12``. Each panel draws the points of
every scan placed with that run's own odometry (the map as the odometry sees
it; points of a sector left out are dropped, as RKO-LIO drops them from its
map), the current scan coloured by azimuth sector, the street as it really is
(outlines) and the true and estimated robot positions. The graphs show the
along-track error of both runs and the sector consistency check of the first
run, with the warning ``slam_health_monitor`` raises from it (1 s median at
least 0.12 m, held for ``event_hold_sec`` = 5 s after the last raised scan).
Every number on screen comes from the two runs. Reproduce::

    python3 tools/rne_active_slam_env/run_truck_scenario.py --scenario alongside \
      --sector-check --out /tmp/truck_off
    python3 tools/rne_active_slam_env/run_truck_scenario.py --scenario alongside \
      --sector-check --sector-reject 0.12 --out /tmp/truck_on
    python3 tools/readme_media/truck_demo/render_truck_failure_demo.py \
      --off /tmp/truck_off --on /tmp/truck_on --out /tmp/truck_demo
"""

from __future__ import annotations

import argparse
import csv
import json
import shutil
import subprocess
from pathlib import Path

import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle

import numpy as np

THRESHOLD_M = 0.12
WINDOW_S = 1.0
HOLD_S = 5.0
SECTORS = 4
SECTOR_COLORS = ['#4ea1ff', '#6fdc8c', '#c58cff', '#ffb04e']  # ahead, left, behind, right
SECTOR_NAMES = ['ahead', 'left', 'behind', 'right']
OFF_COLOR = '#ff5a5f'
ON_COLOR = '#3ddc97'
BG = '#0f1419'
PANEL = '#161c23'
TEXT = '#e6edf3'
MUTED = '#8b98a5'
GRID_M = 0.1
VIEW_BEHIND_M = 27.0
VIEW_AHEAD_M = 21.0
VIEW_Y = (-10.5, 8.5)
PANEL_RECTS = ([0.015, 0.505, 0.645, 0.375], [0.015, 0.075, 0.645, 0.375])
MAP_DECAY = 0.96  # per video frame: the map shows roughly the last 2.5 s of scans
TRUCK_Y = (-4.0, -1.5)  # the truck's sides: 1.5 m gap, 2.5 m wide
TRUCK_LENGTH_M = 12.0


def read_csv(path):
    """Columns of a CSV with a header row, as float arrays."""
    with open(path, newline='', encoding='utf-8') as f:
        rows = list(csv.DictReader(f))
    return {k: np.array([float(r[k]) for r in rows]) for k in rows[0]}


def quat_to_matrix(q):
    """Rotation matrix of a quaternion given as x, y, z, w."""
    x, y, z, w = q
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def load_run(run_dir):
    """Frames, sector check and odometry (scans in the odometry frame) of one run."""
    run_dir = Path(run_dir)
    frames = read_csv(run_dir / 'frames.csv')
    sector = read_csv(run_dir / 'sector.csv')
    data = np.load(run_dir / 'odometry.npz', allow_pickle=False)
    splits = np.cumsum(data['scan_sizes'])[:-1]
    scans = np.split(data['scan_points'], splits)
    ext = data['lidar2base']
    r_lb, t_lb = quat_to_matrix(ext[:4]), ext[4:7]
    times = (data['time_ns'] - data['time_ns'][0]) * 1e-9 + sector['time'][0]
    placed, local_sector = [], []
    for pose, scan in zip(data['pose'], scans):
        base = scan.astype(float) @ r_lb.T + t_lb
        az = np.arctan2(base[:, 1], base[:, 0])
        width = 2.0 * np.pi / SECTORS
        local_sector.append(((az + 0.5 * width + 2.0 * np.pi) // width).astype(int) % SECTORS)
        placed.append(base @ quat_to_matrix(pose[3:7]).T + pose[:3])
    rejected = sector.get('rejected_sectors', np.zeros_like(sector['time'])).astype(int)
    return {'frames': frames, 'sector': sector, 'times': times, 'poses': data['pose'],
            'scans': placed, 'scan_sector': local_sector, 'rejected': rejected}


def rejected_at(run, index):
    """Return the rejected-sector mask of odometry output `index` (by time, from sector.csv)."""
    t = run['times'][index]
    i = int(np.argmin(np.abs(run['sector']['time'] - t)))
    return int(run['rejected'][i])


def health_warning(sector):
    """Return the sector check's 1 s median and the monitor's WARN state at each scan."""
    t, v = sector['time'], np.nan_to_num(sector['disagreement_m'])
    median = np.zeros_like(t)
    warn = np.zeros(len(t), bool)
    last_raised = -np.inf
    for i in range(len(t)):
        window = v[(t > t[i] - WINDOW_S) & (t <= t[i])]
        median[i] = np.median(window)
        if len(window) >= 3 and median[i] >= THRESHOLD_M:
            last_raised = t[i]
        warn[i] = t[i] - last_raised <= HOLD_S
    return median, warn


def street_outlines(world):
    """Return the world's static boxes above the floor as (x0, y0, w, h) rectangles."""
    out = []
    for box in world['boxes']:
        if box['max'][2] <= 0.2:
            continue
        x0, y0 = box['min'][0], box['min'][1]
        out.append((x0, y0, box['max'][0] - x0, box['max'][1] - y0))
    return out


class MapGrid:
    """2D histogram of the points (0.3-3.5 m high) placed with one run's odometry."""

    def __init__(self, x_range, y_range):
        """Cover x_range by y_range [m] at GRID_M."""
        self.x0, self.y0 = x_range[0], y_range[0]
        self.nx = int((x_range[1] - x_range[0]) / GRID_M)
        self.ny = int((y_range[1] - y_range[0]) / GRID_M)
        self.counts = np.zeros((self.ny, self.nx), np.float32)
        self.extent = (x_range[0], x_range[1], y_range[0], y_range[1])

    def decay(self):
        """Fade the older points."""
        self.counts *= MAP_DECAY

    def add(self, points):
        """Count the points (N x 3, odometry frame) into the grid."""
        keep = (points[:, 2] > 0.3) & (points[:, 2] < 3.5)
        ix = ((points[keep, 0] - self.x0) / GRID_M).astype(int)
        iy = ((points[keep, 1] - self.y0) / GRID_M).astype(int)
        ok = (ix >= 0) & (ix < self.nx) & (iy >= 0) & (iy < self.ny)
        np.add.at(self.counts, (iy[ok], ix[ok]), 1.0)

    def image(self):
        """Log counts, masked where empty."""
        return np.ma.masked_less(np.log1p(self.counts), 0.05)


def draw_panel(fig, ax, title, color, run, grid, index, outlines, truth_xy, truck_cx,
               rejected_mask, show_legend=False):
    """One top-down view: map, current scan by sector, street outlines, robots."""
    est = run['poses'][index][:2]
    cx = truth_xy[0]
    ax.set_facecolor(PANEL)
    ax.imshow(grid.image(), origin='lower', extent=grid.extent, cmap='bone', vmin=0.0,
              vmax=3.5, interpolation='nearest', aspect='auto', alpha=0.75)
    for (x0, y0, w, h) in outlines:
        if x0 + w < cx - VIEW_BEHIND_M - 2 or x0 > cx + VIEW_AHEAD_M + 2:
            continue
        ax.add_patch(Rectangle((x0, y0), w, h, fill=False, ec='#3d7bb8', lw=0.8, alpha=0.8))
    if np.isfinite(truck_cx):
        ax.add_patch(Rectangle((truck_cx - 0.5 * TRUCK_LENGTH_M, TRUCK_Y[0]), TRUCK_LENGTH_M,
                               TRUCK_Y[1] - TRUCK_Y[0], fill=False, ec='white', lw=1.0, ls='--',
                               alpha=0.7))
        ax.text(truck_cx, TRUCK_Y[0] - 0.4, 'truck (true position)', color=MUTED, fontsize=9,
                ha='center', va='top')
    scan = run['scans'][index]
    sector = run['scan_sector'][index]
    keep = (scan[:, 2] > 0.3) & (scan[:, 2] < 3.5)
    step = max(1, int(keep.sum() / 5000))
    for s in range(SECTORS):
        sel = np.where(keep & (sector == s))[0][::step]
        if rejected_mask & (1 << s):
            ax.scatter(scan[sel, 0], scan[sel, 1], s=2.5, c='#59636d', lw=0, alpha=0.7)
        else:
            ax.scatter(scan[sel, 0], scan[sel, 1], s=3.0, c=SECTOR_COLORS[s], lw=0, alpha=0.95)
    ax.plot(truth_xy[0], truth_xy[1], marker='o', ms=10, mfc='none', mec='white', mew=1.8)
    ax.plot(est[0], est[1], marker='o', ms=7, color=color, mec='black', mew=0.8)
    error = est[0] - truth_xy[0]
    if abs(error) > 0.15:
        ax.annotate('', xy=(est[0], truth_xy[1] + 1.2), xytext=(truth_xy[0], truth_xy[1] + 1.2),
                    arrowprops={'arrowstyle': '->', 'color': color, 'lw': 2})
    box = PANEL_RECTS[0] if show_legend else PANEL_RECTS[1]
    x0, y1, x1 = box[0], box[1] + box[3], box[0] + box[2]
    fig.text(x0, y1 + 0.008, title, va='bottom', ha='left', color=color, fontsize=13,
             fontweight='bold')
    fig.text(x1, y1 + 0.008, f'error {error:+.2f} m', va='bottom', ha='right',
             color=color, fontsize=13, fontweight='bold', family='DejaVu Sans Mono')
    if rejected_mask:
        names = ', '.join(SECTOR_NAMES[s] for s in range(SECTORS) if rejected_mask & (1 << s))
        ax.text(0.99, 0.04, f'sector left out: {names}', transform=ax.transAxes, va='bottom',
                ha='right', color=TEXT, fontsize=11,
                bbox={'boxstyle': 'round,pad=0.3', 'fc': '#2b333c', 'ec': 'none'})
    ax.set_xlim(cx - VIEW_BEHIND_M, cx + VIEW_AHEAD_M)
    ax.set_ylim(*VIEW_Y)
    ax.set_aspect('equal', adjustable='datalim')
    if show_legend:
        x, y = PANEL_RECTS[1][0], 0.022
        fig.text(x, y, 'scan by azimuth sector:', color=MUTED, fontsize=10, va='center')
        x += 0.135
        for name, c in zip(SECTOR_NAMES, SECTOR_COLORS):
            fig.text(x, y, name, color=c, fontsize=10, va='center', fontweight='bold')
            x += 0.055
        fig.text(x + 0.01, y, '\u25cb true position    \u25cf estimate    \u25ad street (true)',
                 color=MUTED, fontsize=10, va='center')
    ax.set_xticks([])
    ax.set_yticks([])
    for spine in ax.spines.values():
        spine.set_color('#2b333c')


CAPTIONS = [
    (0.0, 'A truck comes up from behind and keeps pace 1.5 m to the right'),
    (3.0, 'Its points pull the registration along with it'),
    (4.0, 'Sector consistency check: one azimuth sector disagrees with the rest'),
    (9.0, 'Plain RKO-LIO slips with the truck. Left out, the sector cannot drag it'),
    (14.0, 'Health check warned before the slip; the sector rejection kept it to 0.5 m'),
]


def caption_at(t):
    """Return the caption shown at video time t."""
    text = CAPTIONS[0][1]
    for start, caption in CAPTIONS:
        if t >= start:
            text = caption
    return text


def card(path, lines, size=(12.8, 7.2)):
    """Write a full-frame text card: list of (text, fontsize, color, weight)."""
    fig = plt.figure(figsize=size, dpi=100, facecolor=BG)
    y = 0.5 + 0.055 * (len(lines) - 1)
    for text, fontsize, color, weight in lines:
        fig.text(0.5, y, text, ha='center', va='center', fontsize=fontsize, color=color,
                 fontweight=weight)
        y -= 0.11
    fig.savefig(path, facecolor=BG)
    plt.close(fig)


def render(args, out_dir):
    """Write the frames; return their directory."""
    off, on = load_run(args.off), load_run(args.on)
    world = json.loads((Path(args.off) / 'world.json').read_text(encoding='utf-8'))
    outlines = street_outlines(world)
    median, warn = health_warning(off['sector'])
    st = off['sector']['time']
    frame_dir = out_dir / 'frames'
    if frame_dir.exists():
        shutil.rmtree(frame_dir)
    frame_dir.mkdir(parents=True)
    count = 0

    def save(fig):
        nonlocal count
        fig.savefig(frame_dir / f'frame_{count:04d}.png', facecolor=BG)
        plt.close(fig)
        count += 1

    # Title card, held for args.card_s.
    title = frame_dir / 'title.png'
    card(title, [('A truck beside the robot drags LiDAR odometry', 26, TEXT, 'bold'),
                 ('Detect it, then leave it out', 22, ON_COLOR, 'bold'),
                 ('lidarslam-ros2 failure detection  ·  RKO-LIO fork  ·  '
                  'simulated Livox Mid-360', 13, MUTED, 'normal')])
    for _ in range(int(args.card_s * args.fps)):
        shutil.copy(title, frame_dir / f'frame_{count:04d}.png')
        count += 1

    x_range = (-40.0, 140.0)
    grids = {'off': MapGrid(x_range, VIEW_Y), 'on': MapGrid(x_range, VIEW_Y)}
    added = {'off': 0, 'on': 0}
    ft = off['frames']['t']
    for t in np.arange(0.2, args.end_s + 1e-9, 1.0 / args.fps):
        fig = plt.figure(figsize=(12.8, 7.2), dpi=100, facecolor=BG)
        idx = {}
        for name, run in (('off', off), ('on', on)):
            i = int(np.searchsorted(run['times'], t, side='right')) - 1
            i = max(i, 0)
            if added[name] <= i:
                grids[name].decay()
            while added[name] <= i:
                k = added[name]
                points = run['scans'][k]
                mask = rejected_at(run, k)
                if mask:
                    keep = np.ones(len(points), bool)
                    for s in range(SECTORS):
                        if mask & (1 << s):
                            keep &= run['scan_sector'][k] != s
                    points = points[keep]
                grids[name].add(points)
                added[name] += 1
            idx[name] = i
        j = int(np.argmin(np.abs(ft - t)))
        truth = (off['frames']['truth_x'][j], off['frames']['truth_y'][j])
        fig.text(0.02, 0.955, caption_at(t), color=TEXT, fontsize=16, fontweight='bold',
                 va='center')
        fig.text(0.98, 0.955, f't = {t:4.1f} s', color=MUTED, fontsize=13, va='center',
                 ha='right', family='DejaVu Sans Mono')
        truck_cx = off['frames']['truck_x'][j]
        ax_off = fig.add_axes(PANEL_RECTS[0])
        ax_on = fig.add_axes(PANEL_RECTS[1])
        draw_panel(fig, ax_off, 'RKO-LIO', OFF_COLOR, off, grids['off'], idx['off'], outlines,
                   truth, truck_cx, 0, show_legend=True)
        draw_panel(fig, ax_on, 'RKO-LIO + sector_reject_disagreement', ON_COLOR, on, grids['on'],
                   idx['on'], outlines, truth, truck_cx, rejected_at(on, idx['on']))

        # Along-track error of both runs.
        ax_e = fig.add_axes([0.715, 0.565, 0.27, 0.32], facecolor=PANEL)
        for name, run, color in (('off', off, OFF_COLOR), ('on', on, ON_COLOR)):
            f = run['frames']
            sel = f['t'] <= t
            ax_e.plot(f['t'][sel], f['along_error'][sel], color=color, lw=2)
        ax_e.set_xlim(0, args.end_s)
        ax_e.set_ylim(-3.9, 0.4)
        ax_e.axhline(0, color='#3a444f', lw=0.8)
        ax_e.set_title('along-track error [m]', color=TEXT, fontsize=12, loc='left')
        # Sector check of the plain run, and the health warning.
        ax_s = fig.add_axes([0.715, 0.09, 0.27, 0.32], facecolor=PANEL)
        sel = st <= t
        ax_s.plot(st[sel], np.nan_to_num(off['sector']['disagreement_m'][sel]), color='#5b6670',
                  lw=0.8, label='per scan')
        ax_s.plot(st[sel], median[sel], color='#ffd166', lw=2, label='1 s median')
        ax_s.axhline(THRESHOLD_M, color=OFF_COLOR, ls='--', lw=1.2)
        ax_s.text(0.3, THRESHOLD_M + 0.008, '0.12 m', color=OFF_COLOR, fontsize=10)
        on_span = sel & warn
        if on_span.any():
            ax_s.fill_between(st, 0, 0.3, where=on_span, color=OFF_COLOR, alpha=0.18, lw=0)
        ax_s.set_xlim(0, args.end_s)
        ax_s.set_ylim(0, 0.3)
        ax_s.set_title('sector disagreement [m]', color=TEXT, fontsize=12, loc='left')
        ax_s.legend(loc='upper right', bbox_to_anchor=(1.0, 0.8), fontsize=9, facecolor=PANEL,
                    edgecolor='none',
                    labelcolor=TEXT)
        k = int(np.searchsorted(st, t, side='right')) - 1
        if k >= 0 and warn[k]:
            ax_s.text(0.03, 0.93, 'WARN  HEALTH_SECTOR_DISAGREEMENT', color='white', fontsize=10,
                      fontweight='bold', ha='left', va='top', transform=ax_s.transAxes,
                      bbox={'boxstyle': 'round,pad=0.35', 'fc': '#c4363b', 'ec': 'none'})
        for ax in (ax_e, ax_s):
            ax.tick_params(colors=MUTED, labelsize=9)
            for spine in ax.spines.values():
                spine.set_color('#2b333c')
            ax.set_xlabel('time [s]', color=MUTED, fontsize=9)
        save(fig)
    last = frame_dir / f'frame_{count - 1:04d}.png'
    for _ in range(int(1.5 * args.fps)):
        shutil.copy(last, frame_dir / f'frame_{count:04d}.png')
        count += 1

    off_end = read_metrics(args.off)['final_along_error_m']
    on_end = read_metrics(args.on)['final_along_error_m']
    end = frame_dir / 'end.png'
    card(end, [('Truck alongside, 86 m drive', 16, MUTED, 'normal'),
               (f'{abs(off_end):.2f} m  →  {abs(on_end):.2f} m', 40, ON_COLOR, 'bold'),
               ('Warned by slam_health_monitor (HEALTH_SECTOR_DISAGREEMENT) '
                'as the truck closed in', 14, TEXT, 'normal'),
               ('No warning and identical poses on HILTI 2022 exp01 / exp07 '
                'and GEODE tunnel4_gamma', 14, TEXT, 'normal'),
               ('rko_lio: point_to_plane_diagnostics: true   sector_reject_disagreement: 0.12',
                13, MUTED, 'normal')])
    for _ in range(int(args.card_s * 1.3 * args.fps)):
        shutil.copy(end, frame_dir / f'frame_{count:04d}.png')
        count += 1
    title.unlink()
    end.unlink()
    return frame_dir


def read_metrics(run_dir):
    """Return a run's metrics.json."""
    return json.loads((Path(run_dir) / 'metrics.json').read_text(encoding='utf-8'))


def encode(frame_dir, out_dir, fps):
    """MP4 (H.264) and a palette-optimized GIF from the frames."""
    ffmpeg = shutil.which('ffmpeg')
    if ffmpeg is None:
        print('ffmpeg not found; frames are in', frame_dir)
        return
    pattern = str(frame_dir / 'frame_%04d.png')
    subprocess.run([ffmpeg, '-y', '-loglevel', 'error', '-framerate', str(fps), '-i', pattern,
                    '-c:v', 'libx264', '-pix_fmt', 'yuv420p', '-crf', '22',
                    str(out_dir / 'truck_failure_demo.mp4')], check=True)
    subprocess.run([ffmpeg, '-y', '-loglevel', 'error', '-framerate', str(fps), '-i', pattern,
                    '-vf', 'fps=6,scale=720:-1:flags=lanczos,split[a][b];'
                    '[a]palettegen=max_colors=48[p];[b][p]paletteuse=dither=none',
                    str(out_dir / 'truck_failure_demo.gif')], check=True)


def main(argv=None):
    """Render and encode."""
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('--off', required=True, help='run_truck_scenario.py output, plain')
    parser.add_argument('--on', required=True,
                        help='run_truck_scenario.py output, with --sector-reject 0.12')
    parser.add_argument('--out', required=True, type=Path)
    parser.add_argument('--end-s', type=float, default=20.0, help='simulated seconds shown')
    parser.add_argument('--fps', type=int, default=10)
    parser.add_argument('--card-s', type=float, default=3.0)
    args = parser.parse_args(argv)
    args.out.mkdir(parents=True, exist_ok=True)
    frame_dir = render(args, args.out)
    encode(frame_dir, args.out, args.fps)
    print('wrote', args.out / 'truck_failure_demo.mp4')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
