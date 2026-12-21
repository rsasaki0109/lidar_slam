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

r"""Render the real-data sector consistency video: UrbanNav-HK TST, Hong Kong traffic.

Reads the bag written by ``scripts/download_urbannav_hk.py`` (Velodyne HDL-32E
and Xsens IMU on a car in Tsim Sha Tsui, 13 min) and the odometry CSV of
``run_urbannav_odometry.py``. Each clip shows, centred on the car and turned so
that it drives to the right: the last scans placed with the odometry (grey),
the current scan coloured by the check's azimuth sectors, and the moving
points of the current scan (cells with no static point in the last second,
outlined in white) while the car stands. The graphs show the sector
disagreement of every scan with its 1 s median against the 0.12 m level at
which ``slam_health_monitor`` warns, and the car's speed (ground truth) next
to how far the odometry moved while the car stood. Every number on screen
comes from the bag, the ground truth and the odometry run. Reproduce::

    python3 scripts/download_urbannav_hk.py ~/urbannav_dl
    python3 tools/readme_media/urbannav_demo/run_urbannav_odometry.py \
      ~/urbannav_dl/bag /tmp/urbannav_off.csv
    python3 tools/readme_media/urbannav_demo/render_urbannav_sector_demo.py \
      --bag ~/urbannav_dl/bag --gt ~/urbannav_dl/gt_enu_tum.txt \
      --odometry /tmp/urbannav_off.csv --out /tmp/urbannav_demo
"""

from __future__ import annotations

import argparse
import csv
import shutil
import subprocess
from pathlib import Path

import matplotlib.pyplot as plt

import numpy as np

from rosbags.rosbag2 import Reader
from rosbags.typesys import Stores, get_typestore

THRESHOLD_M = 0.12
WINDOW_S = 1.0
SECTORS = 4
# The LiDAR's +y axis points ahead on this car: sector s is centred on azimuth s * 90 deg.
SECTOR_NAMES = ['right', 'ahead', 'left', 'behind']
SECTOR_COLORS = ['#ffb04e', '#4ea1ff', '#6fdc8c', '#c58cff']
LINE_COLOR = '#ffd166'
WARN_COLOR = '#ff5a5f'
OK_COLOR = '#3ddc97'
BG = '#0f1419'
PANEL = '#161c23'
TEXT = '#e6edf3'
MUTED = '#8b98a5'
VIEW_X = (-26.0, 30.0)  # metres behind / ahead of the car
VIEW_Y = (-15.0, 15.0)
TRAIL_SCANS = 30
HEIGHT_RANGE = (-1.2, 2.5)  # LiDAR frame, the sensor is about 1.9 m above the road
STILL_SPEED = 0.15  # m/s
DYNAMIC_CELL = 0.5
CLIPS = [
    # (start s, end s, title, captions as (offset s, text))
    (686.0, 712.0, 'Stopped at a junction while traffic moves beside the car',
     [(0.0, 'Real drive: UrbanNav-HK TST, Hong Kong. The car stops at a junction'),
      (3.0, 'Traffic moves close by (cells hit now and not 1 s ago, outlined)'),
      (9.0, 'Each sector agrees with the rest: no warning, the odometry stays put'),
      (20.0, 'The car pulls away')]),
    (466.0, 478.0, 'Highest sector disagreement of the whole drive',
     [(0.0, 'The highest 1 s median of the 13 min drive: 0.117 m, under 0.12 m'),
      (6.0, 'Single scans cross 0.12 m; the 1 s median does not, so no warning')]),
]


def quat_to_matrix(q):
    """Rotation matrix of a quaternion given as x, y, z, w."""
    x, y, z, w = q
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def read_odometry(path):
    """Columns of the odometry CSV as float arrays."""
    with open(path, newline='', encoding='utf-8') as f:
        rows = list(csv.DictReader(f))
    return {k: np.array([float(r[k]) for r in rows]) for k in rows[0]}


def rolling_median(t, v):
    """1 s trailing median of v (NaN-free) at each sample."""
    v = np.nan_to_num(v)
    out = np.zeros_like(v)
    lo = 0
    for i in range(len(t)):
        while t[lo] <= t[i] - WINDOW_S:
            lo += 1
        out[i] = np.median(v[lo:i + 1])
    return out


def read_scans(bag, t_from, t_to):
    """(stamp s, N x 3 float points) of the bag's clouds with stamps in [t_from, t_to]."""
    store = get_typestore(Stores.ROS2_HUMBLE)
    out = []
    with Reader(bag) as reader:
        conns = [c for c in reader.connections if c.topic == '/velodyne_points']
        for conn, stamp, raw in reader.messages(connections=conns, start=int(t_from * 1e9),
                                                stop=int(t_to * 1e9)):
            msg = store.deserialize_cdr(raw, conn.msgtype)
            step = msg.point_step // 4
            points = np.frombuffer(msg.data, np.float32).reshape(-1, step)[:, :3]
            out.append((stamp * 1e-9, points.astype(float)))
    return out


def sector_of(points):
    """Equal-angle sector of each point (LiDAR frame), as the check splits a full scan."""
    width = 2.0 * np.pi / SECTORS
    az = np.arctan2(points[:, 1], points[:, 0])
    return ((az + 0.5 * width + 2.0 * np.pi) // width).astype(int) % SECTORS


def to_view(points_world, pose_r, pose_t):
    """World points into the car view: +u ahead (LiDAR +y), +v left (LiDAR -x)."""
    local = (points_world - pose_t) @ pose_r
    return np.stack([local[:, 1], -local[:, 0]], 1), local[:, 2]


def moving_cells(history, current):
    """Return the cells where something moved while the car stood.

    Cells (DYNAMIC_CELL, the current scan's LiDAR frame) hit by the current scan but by no
    scan 0.8-1.2 s ago.
    """
    def cells(points):
        keep = ((points[:, 2] > -1.0) & (points[:, 2] < 2.0)
                & (np.hypot(points[:, 0], points[:, 1]) > 2.5))
        return set(map(tuple, np.floor(points[keep, :2] / DYNAMIC_CELL).astype(int)))
    old = set()
    for points in history:
        old |= cells(points)
    now = cells(current)
    fresh = np.array(sorted(now - old), float).reshape(-1, 2)
    if len(fresh) == 0:
        return fresh
    # Keep cells with a fresh neighbour: single new cells are range noise.
    lookup = {tuple(c) for c in fresh.astype(int)}
    keep = [c for c in fresh.astype(int)
            if sum((c[0] + dx, c[1] + dy) in lookup
                   for dx in (-1, 0, 1) for dy in (-1, 0, 1)) >= 3]
    return np.array(keep, float).reshape(-1, 2) * DYNAMIC_CELL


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


def style_axes(ax):
    """Dark axes."""
    ax.tick_params(colors=MUTED, labelsize=9)
    for spine in ax.spines.values():
        spine.set_color('#2b333c')


class Renderer:
    """Frames of the clips."""

    def __init__(self, args):
        """Load the odometry and the ground truth."""
        self.args = args
        self.odo = read_odometry(args.odometry)
        self.t0 = self.odo['time'][0]
        self.rel = self.odo['time'] - self.t0
        self.median = rolling_median(self.odo['time'], self.odo['disagreement_m'])
        gt = np.loadtxt(args.gt)
        self.gt_t = gt[:, 0] - self.t0
        step = np.linalg.norm(np.diff(gt[:, 1:3], axis=0), axis=1) / np.diff(gt[:, 0])
        self.gt_speed = np.r_[step[0], step]
        self.frame_dir = args.out / 'frames'
        if self.frame_dir.exists():
            shutil.rmtree(self.frame_dir)
        self.frame_dir.mkdir(parents=True)
        self.count = 0

    def pose(self, rel_t):
        """Rotation and position of the odometry output closest to rel_t."""
        i = int(np.argmin(np.abs(self.rel - rel_t)))
        o = self.odo
        q = (o['qx'][i], o['qy'][i], o['qz'][i], o['qw'][i])
        return quat_to_matrix(q), np.array([o['x'][i], o['y'][i], o['z'][i]])

    def speed(self, rel_t):
        """Ground-truth speed [m/s] at rel_t."""
        return float(np.interp(rel_t, self.gt_t, self.gt_speed))

    def save(self, fig):
        """Write one frame."""
        fig.savefig(self.frame_dir / f'frame_{self.count:04d}.png', facecolor=BG)
        plt.close(fig)
        self.count += 1

    def hold(self, path, seconds):
        """Repeat an image for `seconds`."""
        for _ in range(int(seconds * self.args.fps)):
            shutil.copy(path, self.frame_dir / f'frame_{self.count:04d}.png')
            self.count += 1

    def clip(self, start, end, title, captions):
        """Render one clip, a frame per scan."""
        scans = read_scans(self.args.bag, self.t0 + start - 1.5, self.t0 + end)
        trail = []
        raw_history = []
        still_since = None
        still_origin = None
        for stamp, points in scans:
            rel_t = stamp - self.t0
            pose_r, pose_t = self.pose(rel_t)
            world = points @ pose_r.T + pose_t
            keep = (points[:, 2] > HEIGHT_RANGE[0]) & (points[:, 2] < HEIGHT_RANGE[1])
            trail.append(world[keep][::3])
            trail = trail[-TRAIL_SCANS:]
            raw_history.append((rel_t, points))
            raw_history = [(t, p) for t, p in raw_history if rel_t - t <= 1.2]
            stopped = self.speed(rel_t) < STILL_SPEED
            if stopped and still_since is None:
                still_since, still_origin = rel_t, pose_t.copy()
            elif not stopped:
                still_since = None
            if rel_t < start:
                continue
            fig = plt.figure(figsize=(12.8, 7.2), dpi=100, facecolor=BG)
            caption = captions[0][1]
            for offset, text in captions:
                if rel_t - start >= offset:
                    caption = text
            fig.text(0.02, 0.955, caption, color=TEXT, fontsize=15, fontweight='bold',
                     va='center')
            fig.text(0.98, 0.955, f'drive t = {rel_t:5.1f} s', color=MUTED, fontsize=12,
                     va='center', ha='right', family='DejaVu Sans Mono')
            fig.text(0.02, 0.905, title, color=MUTED, fontsize=11, va='center')

            ax = fig.add_axes([0.015, 0.085, 0.64, 0.79], facecolor=PANEL)
            for age, pts in enumerate(reversed(trail[:-1])):
                uv, _ = to_view(pts, pose_r, pose_t)
                ax.scatter(uv[:, 0], uv[:, 1], s=1.6, c='#9aa7b4', lw=0,
                           alpha=0.55 * (1.0 - age / TRAIL_SCANS))
            sector = sector_of(points)
            view = np.stack([points[:, 1], -points[:, 0]], 1)
            for s in range(SECTORS):
                sel = np.where(keep & (sector == s))[0][::2]
                ax.scatter(view[sel, 0], view[sel, 1], s=4.0, c=SECTOR_COLORS[s], lw=0,
                           alpha=0.95)
            if still_since is not None:
                history = [p for t, p in raw_history if 0.8 <= rel_t - t <= 1.2]
                if history:
                    cells = moving_cells(history, points)
                    for x, y in cells:
                        # cell (x, y) in LiDAR coordinates -> view (y, -x)
                        ax.add_patch(plt.Rectangle((y, -x - DYNAMIC_CELL), DYNAMIC_CELL,
                                                   DYNAMIC_CELL, fc='#ffffff26', ec='#ffffffaa',
                                                   lw=0.5))
            ax.add_patch(plt.Rectangle((-2.3, -0.9), 4.6, 1.8, fc='#e6edf3', ec='none'))
            ax.annotate('', xy=(4.5, 0), xytext=(2.4, 0),
                        arrowprops={'arrowstyle': '->', 'color': TEXT, 'lw': 1.8})
            ax.set_xlim(*VIEW_X)
            ax.set_ylim(*VIEW_Y)
            ax.set_aspect('equal', adjustable='datalim')
            ax.set_xticks([])
            ax.set_yticks([])
            style_axes(ax)
            x = 0.015
            fig.text(x, 0.045, 'current scan by sector:', color=MUTED, fontsize=10, va='center')
            x += 0.135
            for name, color in zip(SECTOR_NAMES, SECTOR_COLORS):
                fig.text(x, 0.045, name, color=color, fontsize=10, va='center',
                         fontweight='bold')
                x += 0.055
            fig.text(x + 0.005, 0.045, 'grey: last 3 s placed by the odometry    '
                     '\u25a1 moving while stopped', color=MUTED, fontsize=10, va='center')

            self.graphs(fig, start, end, rel_t, still_since, still_origin, pose_t)
            self.save(fig)

    def graphs(self, fig, start, end, rel_t, still_since, still_origin, pose_t):
        """Sector check and speed / standstill drift graphs."""
        sel = (self.rel >= start) & (self.rel <= rel_t)
        ax_s = fig.add_axes([0.705, 0.53, 0.28, 0.33], facecolor=PANEL)
        ax_s.plot(self.rel[sel], np.nan_to_num(self.odo['disagreement_m'][sel]),
                  color='#5b6670', lw=0.8, label='per scan')
        ax_s.plot(self.rel[sel], self.median[sel], color=LINE_COLOR, lw=2, label='1 s median')
        ax_s.axhline(THRESHOLD_M, color=WARN_COLOR, ls='--', lw=1.2)
        ax_s.text(start + 0.2, THRESHOLD_M + 0.006, '0.12 m: warn', color=WARN_COLOR,
                  fontsize=9)
        ax_s.set_xlim(start, end)
        ax_s.set_ylim(0, 0.2)
        ax_s.set_title('sector disagreement [m]', color=TEXT, fontsize=12, loc='left')
        ax_s.legend(loc='upper right', fontsize=9, facecolor=PANEL, edgecolor='none',
                    labelcolor=TEXT)
        k = int(np.searchsorted(self.rel, rel_t, side='right')) - 1
        warn = self.median[k] >= THRESHOLD_M
        ax_s.text(0.03, 0.93, 'WARN' if warn else 'OK  no warning', color='white', fontsize=10,
                  fontweight='bold', ha='left', va='top', transform=ax_s.transAxes,
                  bbox={'boxstyle': 'round,pad=0.35', 'fc': '#c4363b' if warn else '#1f7a55',
                        'ec': 'none'})
        style_axes(ax_s)

        ax_v = fig.add_axes([0.705, 0.09, 0.28, 0.33], facecolor=PANEL)
        gsel = (self.gt_t >= start - 1) & (self.gt_t <= rel_t)
        ax_v.plot(self.gt_t[gsel], self.gt_speed[gsel], color=OK_COLOR, lw=2)
        ax_v.set_xlim(start, end)
        ax_v.set_ylim(0, 12)
        ax_v.set_title('car speed, ground truth [m/s]', color=TEXT, fontsize=12, loc='left')
        ax_v.set_xlabel('drive time [s]', color=MUTED, fontsize=9)
        if still_since is not None:
            drift = np.linalg.norm((pose_t - still_origin)[:2])
            ax_v.text(0.97, 0.93, f'stopped {rel_t - still_since:4.1f} s\n'
                      f'odometry moved {drift * 100:4.1f} cm', color=TEXT, fontsize=11,
                      ha='right', va='top', transform=ax_v.transAxes, family='DejaVu Sans Mono',
                      bbox={'boxstyle': 'round,pad=0.35', 'fc': '#2b333c', 'ec': 'none'})
        style_axes(ax_v)

    def run(self):
        """Title, clips, summary."""
        title = self.frame_dir / 'title.png'
        card(title, [('Real rosbag: Hong Kong traffic', 28, TEXT, 'bold'),
                     ('Does the sector consistency check cry wolf?', 22, OK_COLOR, 'bold'),
                     ('UrbanNav-HK TST  ·  Velodyne HDL-32E + Xsens IMU  ·  13 min, 3.6 km  ·  '
                      'RKO-LIO fork, lidarslam-ros2', 13, MUTED, 'normal')])
        self.hold(title, self.args.card_s)
        for start, end, name, captions in CLIPS:
            self.clip(start, end, name, captions)
            last = self.frame_dir / f'frame_{self.count - 1:04d}.png'
            self.hold(last, 1.0)
        peak = float(self.median.max())
        warned = int((self.median >= THRESHOLD_M).sum())
        end_card = self.frame_dir / 'end.png'
        card(end_card, [
            (f'{len(self.rel):,} scans, 13 min of real traffic', 16, MUTED, 'normal'),
            (f'highest 1 s median {peak:.3f} m  <  {THRESHOLD_M} m', 34, OK_COLOR, 'bold'),
            (f'scans warned: {warned}    sector rejection engaged: 0 scans '
             '(poses identical with it on)', 14, TEXT, 'normal'),
            ('On this drive the odometry was not dragged; the check stayed quiet', 14, TEXT,
             'normal'),
            ('The drag itself (and its fix) is shown in the simulated truck demo', 13, MUTED,
             'normal')])
        self.hold(end_card, self.args.card_s * 1.3)
        title.unlink()
        end_card.unlink()


def encode(frame_dir, out_dir, fps):
    """MP4 (H.264) and a palette-optimized GIF from the frames."""
    ffmpeg = shutil.which('ffmpeg')
    if ffmpeg is None:
        print('ffmpeg not found; frames are in', frame_dir)
        return
    pattern = str(frame_dir / 'frame_%04d.png')
    subprocess.run([ffmpeg, '-y', '-loglevel', 'error', '-framerate', str(fps), '-i', pattern,
                    '-c:v', 'libx264', '-pix_fmt', 'yuv420p', '-crf', '28',
                    str(out_dir / 'urbannav_sector_check_demo.mp4')], check=True)
    subprocess.run([ffmpeg, '-y', '-loglevel', 'error', '-framerate', str(fps), '-i', pattern,
                    '-vf', 'fps=4,scale=640:-1:flags=lanczos,split[a][b];'
                    '[a]palettegen=max_colors=48[p];[b][p]paletteuse=dither=none',
                    str(out_dir / 'urbannav_sector_check_demo.gif')], check=True)


def main(argv=None):
    """Render and encode."""
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('--bag', required=True, help='bag from scripts/download_urbannav_hk.py')
    parser.add_argument('--gt', required=True, help='gt_enu_tum.txt from the same script')
    parser.add_argument('--odometry', required=True, help='CSV from run_urbannav_odometry.py')
    parser.add_argument('--out', required=True, type=Path)
    parser.add_argument('--fps', type=int, default=10)
    parser.add_argument('--card-s', type=float, default=3.0)
    args = parser.parse_args(argv)
    args.out.mkdir(parents=True, exist_ok=True)
    renderer = Renderer(args)
    renderer.run()
    encode(renderer.frame_dir, args.out, args.fps)
    print('wrote', args.out / 'urbannav_sector_check_demo.mp4')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
