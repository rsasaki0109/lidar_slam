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

r"""Promo video: UrbanNav-HK's odometry climbing 70 m, and the 0.7 deg elevation fix.

Two runs of ``run_urbannav_odometry.py`` over the UrbanNav-HK TST bag, one without the
correction and one with the shipped ``rko_lio_urbannav_hk.yaml`` (0.7 deg), against the
SPAN-CPT ground truth from ``scripts/download_urbannav_hk.py``:

1. Title.
2. Before: the height along the 3.5 km loop, odometry against the ground truth, with the
   route from above.
3. Why: a sketch (angle exaggerated) of beams that read high turning a flat road into a
   shallow cone.
4. After: the corrected run on the same axes.
5. Closing card with the measured numbers.

Reproduce::

    python3 tools/readme_media/urbannav_demo/run_urbannav_odometry.py \
      ~/urbannav_dl/bag /tmp/urbannav_off.csv
    python3 tools/readme_media/urbannav_demo/run_urbannav_odometry.py \
      ~/urbannav_dl/bag /tmp/urbannav_no_offset.csv --set lidar_elevation_offset_deg=0
    python3 tools/readme_media/height_drift_demo/render_height_drift_demo.py \
      --before /tmp/urbannav_no_offset.csv --after /tmp/urbannav_off.csv \
      --gt ~/urbannav_dl/gt_enu_tum.txt --out /tmp/height_drift
"""

from __future__ import annotations

import argparse
import shutil
import subprocess
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402,I202

import numpy as np  # noqa: E402

BG = '#0b0f14'
PANEL = '#121820'
TEXT = '#e6edf3'
MUTED = '#8b98a5'
CYAN = '#4ee1ff'
OK = '#3ddc97'
BAD = '#ff4d5e'
WARN = '#ffb04e'
FPS = 20
W, H = 12.8, 7.2
OFFSET_DEG = 0.7
SKETCH_GAIN = 4.0  # the sketch's angle is exaggerated by this factor
SENSOR_HEIGHT = 1.9
plt.rcParams['font.family'] = ['Inter', 'DejaVu Sans']


def ease(x):
    """Smoothstep of x clipped to 0..1."""
    x = min(max(x, 0.0), 1.0)
    return x * x * (3 - 2 * x)


class Frames:
    """Numbered PNG frames in one directory."""

    def __init__(self, directory):
        """Start an empty frame directory."""
        self.dir = directory
        if directory.exists():
            shutil.rmtree(directory)
        directory.mkdir(parents=True)
        self.count = 0

    def new(self):
        """Return a blank full-frame figure."""
        return plt.figure(figsize=(W, H), dpi=100, facecolor=BG)

    def save(self, fig):
        """Write the figure as the next frame."""
        fig.savefig(self.dir / f'frame_{self.count:04d}.png', facecolor=BG)
        plt.close(fig)
        self.count += 1


def load_run(path, gt):
    """Return distance driven (km), height (m) and the ground truth's height at each output."""
    d = np.genfromtxt(path, delimiter=',', names=True)
    t = d['time']
    step = np.r_[0.0, np.linalg.norm(np.diff(gt[:, 1:3], axis=0), axis=1)]
    dist = np.interp(t, gt[:, 0], np.cumsum(step)) / 1000.0
    gt_z = np.interp(t, gt[:, 0], gt[:, 3])
    return {'t': t, 'km': dist, 'z': d['z'] - d['z'][0], 'gt_z': gt_z - gt_z[0]}


def ape_3d(path, gt):
    """Return the 3D APE RMSE after a rigid (SE(3)) alignment."""
    d = np.genfromtxt(path, delimiter=',', names=True)
    t = d['time']
    m = (gt[:, 0] >= t[0]) & (gt[:, 0] <= t[-1])
    q = np.stack([np.interp(gt[m, 0], t, d[k]) for k in 'xyz'], 1)
    r = gt[m, 1:4]
    mq, mr = q.mean(0), r.mean(0)
    u, _, vt = np.linalg.svd((r - mr).T @ (q - mq))
    s = np.eye(3)
    s[2, 2] = np.sign(np.linalg.det(u @ vt))
    rot = u @ s @ vt
    return float(np.sqrt((np.linalg.norm((q - mq) @ rot.T + mr - r, axis=1) ** 2).mean()))


def chapter(fig, number, title, subtitle, alpha=1.0):
    """Top-left chapter label."""
    fig.text(0.035, 0.935, number, color=CYAN, fontsize=15, fontweight='bold', alpha=alpha,
             family='DejaVu Sans Mono')
    fig.text(0.075, 0.935, title, color=TEXT, fontsize=19, fontweight='bold', alpha=alpha)
    fig.text(0.075, 0.895, subtitle, color=MUTED, fontsize=12, alpha=alpha)


def style(ax):
    """Dark axes."""
    ax.set_facecolor(PANEL)
    for spine in ax.spines.values():
        spine.set_color('#2a3440')
    ax.tick_params(colors=MUTED, labelsize=10)
    ax.grid(color='#1e2833', lw=0.8)


def card(frames, lines, seconds):
    """Draw a text card, faded in line by line."""
    n = int(seconds * FPS)
    for f in range(n):
        fig = frames.new()
        for k, (y, text, size, color, weight) in enumerate(lines):
            a = ease((f - 4 * k) / 8)
            fig.text(0.5, y, text, color=color, fontsize=size, fontweight=weight, ha='center',
                     va='center', alpha=a)
        frames.save(fig)


def height_scene(frames, gt, before, after, mode, seconds):
    """Draw the height along the loop ('before': the uncorrected run, 'after': the fixed one)."""
    n = int(seconds * FPS)
    km_end = before['km'][-1]
    xy = gt[:, 1:3] - gt[0, 1:3]
    step = np.r_[0.0, np.linalg.norm(np.diff(gt[:, 1:3], axis=0), axis=1)]
    gt_km = np.cumsum(step) / 1000.0
    for f in range(n + int(1.5 * FPS)):
        p = ease(min(f / n, 1.0)) if mode == 'before' else min(f / n, 1.0)
        km_now = p * km_end
        fig = frames.new()
        if mode == 'before':
            chapter(fig, '01', 'The odometry climbs a hill that is not there',
                    'UrbanNav-HK TST, Hong Kong  ·  Velodyne HDL-32E + IMU on a car  ·  '
                    '3.5 km loop on flat streets')
        else:
            chapter(fig, '03', 'With the beams corrected by 0.7°',
                    'lidar_elevation_offset_deg: 0.7  ·  same recording, same settings otherwise')
        ax = fig.add_axes([0.07, 0.13, 0.60, 0.68])
        style(ax)
        ax.set_xlim(0, km_end * 1.02)
        ax.set_ylim(-22, 82)
        ax.set_xlabel('distance driven [km]', color=MUTED, fontsize=11)
        ax.set_ylabel('height from the start [m]', color=MUTED, fontsize=11)
        ax.plot(before['km'], before['gt_z'], color=TEXT, lw=2.0, alpha=0.9,
                label='ground truth (SPAN-CPT)')
        if mode == 'before':
            m = before['km'] <= km_now
            ax.plot(before['km'][m], before['z'][m], color=BAD, lw=2.6, label='odometry')
            if m.any():
                i = np.flatnonzero(m)[-1]
                ax.plot(before['km'][i], before['z'][i], 'o', color=BAD, ms=9)
                err = before['z'][i] - before['gt_z'][i]
                fig.text(0.69, 0.72, 'height error', color=MUTED, fontsize=13)
                fig.text(0.69, 0.64, f'{err:+5.1f} m', color=BAD, fontsize=40, fontweight='bold',
                         family='DejaVu Sans Mono')
        else:
            ax.plot(before['km'], before['z'], color=BAD, lw=2.0, alpha=0.30,
                    label='odometry before')
            m = after['km'] <= km_now
            ax.plot(after['km'][m], after['z'][m], color=OK, lw=2.6, label='odometry, corrected')
            if m.any():
                i = np.flatnonzero(m)[-1]
                ax.plot(after['km'][i], after['z'][i], 'o', color=OK, ms=9)
                err = after['z'][i] - after['gt_z'][i]
                fig.text(0.69, 0.72, 'height error', color=MUTED, fontsize=13)
                fig.text(0.69, 0.64, f'{err:+5.1f} m', color=OK, fontsize=40, fontweight='bold',
                         family='DejaVu Sans Mono')
        ax.legend(loc='upper left', facecolor=PANEL, edgecolor='#2a3440', labelcolor=TEXT,
                  fontsize=10)
        # the route from above, with where the car is now
        top = fig.add_axes([0.71, 0.13, 0.25, 0.42])
        top.set_facecolor(BG)
        top.set_aspect('equal')
        top.axis('off')
        top.plot(xy[:, 0], xy[:, 1], color='#2a3440', lw=2.0)
        k = gt_km <= km_now
        top.plot(xy[k, 0], xy[k, 1], color=CYAN, lw=2.0)
        if k.any():
            j = np.flatnonzero(k)[-1]
            top.plot(xy[j, 0], xy[j, 1], 'o', color=CYAN, ms=7)
        fig.text(0.71, 0.565, 'route from above', color=MUTED, fontsize=11)
        if f >= n:
            end = before if mode == 'before' else after
            color = BAD if mode == 'before' else OK
            text = (f'back at the start, {end["z"][-1]:+.0f} m above it' if mode == 'before'
                    else f'back at the start, {end["z"][-1]:+.1f} m')
            fig.text(0.07, 0.045, text, color=color, fontsize=16, fontweight='bold',
                     alpha=ease((f - n) / 6))
        frames.save(fig)


def sketch_scene(frames, seconds):
    """Beams that read high make a flat road look like a cone (angle exaggerated)."""
    n = int(seconds * FPS)
    ranges = np.array([4.0, 5.5, 7.5, 10.0, 13.5, 18.0, 24.0])
    delta = np.radians(OFFSET_DEG * SKETCH_GAIN)
    true_el = np.arctan2(-SENSOR_HEIGHT, ranges)
    dist = np.hypot(ranges, SENSOR_HEIGHT)
    meas = np.stack([dist * np.cos(true_el + delta), dist * np.sin(true_el + delta)], 1)
    true = np.stack([ranges, np.full_like(ranges, -SENSOR_HEIGHT)], 1)
    for f in range(n):
        s = f / FPS
        fig = frames.new()
        chapter(fig, '02', 'Why: the beams read 0.7° high',
                'Side view of one scan, angle drawn ×4 so it can be seen')
        ax = fig.add_axes([0.06, 0.20, 0.88, 0.60])
        ax.set_facecolor(BG)
        ax.axis('off')
        ax.set_xlim(-2.0, 26.0)
        ax.set_ylim(-2.6, 1.2)
        ax.plot([-2, 26], [-SENSOR_HEIGHT, -SENSOR_HEIGHT], color=TEXT, lw=2.5)
        ax.text(25.8, -2.25, 'the road: flat', color=TEXT, fontsize=12, ha='right')
        ax.add_patch(plt.Rectangle((-1.5, -SENSOR_HEIGHT), 3.0, SENSOR_HEIGHT - 0.25,
                                   color='#2a3440'))
        ax.plot(0, 0, 's', color=CYAN, ms=12)
        ax.text(0, 0.35, 'LiDAR', color=CYAN, fontsize=12, ha='center')
        a1 = ease(s / 1.2)
        for p in true:
            ax.plot([0, p[0]], [0, p[1]], color=CYAN, lw=0.8, alpha=0.35 * a1)
            ax.plot(*p, 'o', color=CYAN, ms=6, alpha=a1)
        a2 = ease((s - 1.8) / 1.5)
        fixed = ease((s - 7.6) / 1.2)
        if a2 > 0:
            shown = true + (meas - true) * a2 * (1.0 - fixed)
            color = OK if fixed > 0.5 else BAD
            ax.plot(shown[:, 0], shown[:, 1], 'o', color=color, ms=8)
            ax.plot(shown[:, 0], shown[:, 1], '--', color=color, lw=1.6, alpha=0.8)
            fig.text(0.50, 0.81, 'what the LiDAR reports: the road rises with distance, '
                     'a shallow cone', color=BAD, fontsize=15, fontweight='bold', ha='center',
                     alpha=a2)
        a3 = ease((s - 4.2) / 1.0)
        if a3 > 0:
            fig.text(0.50, 0.13, 'Each scan matched to that slope lifts the car a little: '
                     '+2 cm per metre driven, +70 m over the loop', color=TEXT, fontsize=15,
                     ha='center', alpha=a3)
        a4 = ease((s - 7.0) / 1.0)
        if a4 > 0:
            fig.text(0.50, 0.07, "The fix: lower every point's elevation by 0.7° "
                     '(lidar_elevation_offset_deg)', color=OK, fontsize=15, fontweight='bold',
                     ha='center', alpha=a4)
        frames.save(fig)


def main(argv=None):
    """Render the frames and encode the MP4 and GIF."""
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('--before', required=True, help='CSV with lidar_elevation_offset_deg=0')
    parser.add_argument('--after', required=True, help='CSV with the shipped config (0.7)')
    parser.add_argument('--gt', required=True, help='gt_enu_tum.txt')
    parser.add_argument('--out', required=True, type=Path)
    args = parser.parse_args(argv)
    args.out.mkdir(parents=True, exist_ok=True)
    gt = np.loadtxt(args.gt)
    before = load_run(args.before, gt)
    after = load_run(args.after, gt)
    ape_before, ape_after = ape_3d(args.before, gt), ape_3d(args.after, gt)
    print(f'3D APE {ape_before:.2f} -> {ape_after:.2f} m; loop end {before["z"][-1]:+.1f} -> '
          f'{after["z"][-1]:+.1f} m')
    frames = Frames(args.out / 'frames')
    card(frames, [(0.60, 'The map climbed 70 m', 40, TEXT, 'bold'),
                  (0.48, 'on a flat city loop', 26, BAD, 'bold'),
                  (0.34, 'Real rosbag  ·  UrbanNav-HK, Hong Kong  ·  RKO-LIO + lidarslam-ros2',
                   13, MUTED, 'normal')], 2.8)
    height_scene(frames, gt, before, after, 'before', 6.0)
    sketch_scene(frames, 10.0)
    height_scene(frames, gt, before, after, 'after', 5.0)
    card(frames, [(0.74, 'UrbanNav-HK TST, 3.5 km loop', 15, MUTED, 'normal'),
                  (0.60, f'3D error  {ape_before:.1f} m  →  {ape_after:.1f} m', 38, OK, 'bold'),
                  (0.47, f'height at the loop\'s end  {before["z"][-1]:+.0f} m  →  '
                   f'{after["z"][-1]:+.1f} m', 20, TEXT, 'bold'),
                  (0.35, '0.7° chosen without ground truth: the loop has to end where it began',
                   14, TEXT, 'normal'),
                  (0.22, 'lidarslam-ros2  ·  RKO-LIO fork  ·  lidar_elevation_offset_deg', 12,
                   MUTED, 'normal')], 5.0)
    ffmpeg = shutil.which('ffmpeg')
    if ffmpeg is None:
        print('ffmpeg not found; frames are in', frames.dir)
        return 0
    pattern = str(frames.dir / 'frame_%04d.png')
    mp4 = args.out / 'urbannav_height_drift.mp4'
    subprocess.run([ffmpeg, '-y', '-loglevel', 'error', '-framerate', str(FPS), '-i', pattern,
                    '-c:v', 'libx264', '-pix_fmt', 'yuv420p', '-crf', '24', str(mp4)], check=True)
    subprocess.run([ffmpeg, '-y', '-loglevel', 'error', '-framerate', str(FPS), '-i', pattern,
                    '-vf', 'fps=8,scale=720:-1:flags=lanczos,split[a][b];'
                    '[a]palettegen=max_colors=48[p];[b][p]paletteuse=dither=none',
                    str(args.out / 'urbannav_height_drift.gif')], check=True)
    print('wrote', mp4, frames.count, 'frames')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
