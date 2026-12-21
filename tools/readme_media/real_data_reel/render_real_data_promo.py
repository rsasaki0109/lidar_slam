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

r"""Render the real-rosbag failure detection promo (dark, 1280x720, about 40 s).

Four parts, all from real recordings:

1. Cold open: the 13 min UrbanNav-HK drive (Hong Kong) placed by RKO-LIO, building up in six
   seconds, with the title over it.
2. HILTI 2022 ``exp07_long_corridor``: the translation observability check flags the corridor
   axis (``render_degeneracy_real_demo.py`` output: ``odometry.npz`` and ``localizability.csv``
   with ``point_to_plane_diagnostics``; columns ``t_ratio``, ``t_weak``, ``confirmed``,
   ``t_dir*``).
3. UrbanNav traffic: the car waits at a junction while traffic moves beside it; the sector
   consistency check stays quiet (``render_urbannav_sector_demo.py`` inputs).
4. Closing card with the measured numbers, including what no real recording here shows.

Reproduce (after the two demos' own commands)::

    python3 tools/readme_media/real_data_reel/render_real_data_promo.py \
      --exp07 /tmp/exp07_demo --bag ~/urbannav_dl/bag --gt ~/urbannav_dl/gt_enu_tum.txt \
      --odometry /tmp/urbannav_off.csv --out /tmp/promo
"""

from __future__ import annotations

import argparse
import csv
import importlib.util
import itertools
import shutil
import subprocess
from pathlib import Path

import matplotlib.pyplot as plt
from matplotlib.colors import LinearSegmentedColormap

import numpy as np

from rosbags.rosbag2 import Reader
from rosbags.typesys import Stores, get_typestore

HERE = Path(__file__).resolve().parent
BG = '#0b0f14'
PANEL = '#121820'
TEXT = '#e6edf3'
MUTED = '#8b98a5'
CYAN = '#4ee1ff'
OK = '#3ddc97'
BAD = '#ff4d5e'
WARN = '#ffb04e'
FPS = 10
W, H = 12.8, 7.2
MAP_CMAP = LinearSegmentedColormap.from_list('map', ['#0b0f14', '#14415a', '#2aa3c9', '#bff3ff'])
EXP07_THRESHOLD = 0.06  # translation_weak_ratio default
SECTOR_THRESHOLD = 0.12


def load_module(path, name):
    """Import a sibling render script as a module."""
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


DEGEN = load_module(HERE.parent / 'degeneracy_demo' / 'render_degeneracy_real_demo.py', 'degen')
URBAN = load_module(HERE.parent / 'urbannav_demo' / 'render_urbannav_sector_demo.py', 'urban')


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


def chapter_tag(fig, number, title, subtitle, alpha):
    """Top-left chapter label."""
    if alpha <= 0:
        return
    fig.text(0.035, 0.935, number, color=CYAN, fontsize=15, fontweight='bold', alpha=alpha,
             family='DejaVu Sans Mono')
    fig.text(0.075, 0.935, title, color=TEXT, fontsize=19, fontweight='bold', alpha=alpha)
    fig.text(0.075, 0.895, subtitle, color=MUTED, fontsize=12, alpha=alpha)


def badge(fig, x, y, text, color, size=16, ha='left'):
    """Draw a filled status badge."""
    fig.text(x, y, text, color='white', fontsize=size, fontweight='bold', ha=ha, va='center',
             bbox={'boxstyle': 'round,pad=0.45', 'fc': color, 'ec': 'none'})


# --- 1. cold open ---------------------------------------------------------------------------


def hk_overview(frames, bag, odometry_csv, seconds=4.5):
    """Draw the whole UrbanNav drive placed by the odometry, growing, monitored."""
    odo = URBAN.read_odometry(odometry_csv)
    median = URBAN.rolling_median(odo['time'], odo['disagreement_m'])
    positions = np.stack([odo['x'], odo['y']], 1)
    lo, hi = positions.min(0) - 40.0, positions.max(0) + 40.0
    # Leave the left 40 % of the frame to the title.
    lo[0] -= 1.1 * (hi[0] - lo[0])
    lo[1] -= 0.12 * (hi[1] - lo[1])
    span = hi - lo
    aspect = W / H
    if span[0] / span[1] < aspect:
        grow = span[1] * aspect - span[0]
        lo[0] -= grow / 2
        hi[0] += grow / 2
    else:
        grow = span[0] / aspect - span[1]
        lo[1] -= grow / 2
        hi[1] += grow / 2
    cell = (hi[0] - lo[0]) / 1280.0
    nx, ny = 1280, int(round((hi[1] - lo[1]) / cell))
    counts = np.zeros((ny, nx), np.float32)
    n_frames = int(seconds * FPS)
    total = len(odo['time'])
    per_frame = int(np.ceil(total / (n_frames - 15)))
    stream = iter_scans(bag)
    k = 0
    last_stamp = odo['time'][0]
    for f in range(n_frames):
        for stamp, points in itertools.islice(stream, per_frame):
            k += 1
            last_stamp = stamp
            r, t = urban_pose(odo, stamp)
            keep = (points[:, 2] > -1.6) & (points[:, 2] < 4.0)
            world = points[keep][::2].astype(float) @ r.T + t
            ix = ((world[:, 0] - lo[0]) / cell).astype(int)
            iy = ((world[:, 1] - lo[1]) / cell).astype(int)
            ok = (ix >= 0) & (ix < nx) & (iy >= 0) & (iy < ny)
            np.add.at(counts, (iy[ok], ix[ok]), 1.0)
        done = min(k / total, 1.0)
        head = int(np.searchsorted(odo['time'], last_stamp))
        fig = frames.new()
        ax = fig.add_axes([0, 0, 1, 1], facecolor=BG)
        ax.imshow(np.log1p(counts), origin='lower', extent=(lo[0], hi[0], lo[1], hi[1]),
                  cmap=MAP_CMAP, vmin=0, vmax=4.5, interpolation='bilinear')
        path = positions[:head + 1]
        ax.plot(path[:, 0], path[:, 1], color=WARN, lw=5, alpha=0.18)
        ax.plot(path[:, 0], path[:, 1], color=WARN, lw=1.4, alpha=0.9)
        if done < 1.0:
            ax.plot(*path[-1], 'o', ms=14, color=WARN, alpha=0.3)
            ax.plot(*path[-1], 'o', ms=6, color='white')
        ax.set_xlim(lo[0], hi[0])
        ax.set_ylim(lo[1], hi[1])
        ax.axis('off')
        chapter_tag(fig, '02', 'Rush-hour traffic, Hong Kong',
                    'UrbanNav-HK TST  \u00b7  Velodyne HDL-32E + IMU on a car  \u00b7  '
                    'real recording', ease(f / 6))
        upto = odo['time'] <= last_stamp
        warned = int((median[upto] >= SECTOR_THRESHOLD).sum())
        peak = float(median[upto].max()) if upto.any() else 0.0
        fig.text(0.035, 0.80, 'SLAM HEALTH', color=MUTED, fontsize=12,
                 family='DejaVu Sans Mono', fontweight='bold')
        fig.text(0.035, 0.75, '\u25cf OK' if not warned else '\u25cf WARN',
                 color=OK if not warned else BAD, fontsize=20, fontweight='bold',
                 family='DejaVu Sans Mono')
        fig.text(0.035, 0.705, f'moving-object check: {warned} warnings', color=TEXT,
                 fontsize=12, family='DejaVu Sans Mono')
        fig.text(0.035, 0.67, f'peak {peak:.3f} m  (limit {SECTOR_THRESHOLD} m)', color=MUTED,
                 fontsize=11, family='DejaVu Sans Mono')
        minutes = done * (odo['time'][-1] - odo['time'][0]) / 60.0
        fig.text(0.05, 0.07, f'UrbanNav-HK  ·  Hong Kong  ·  {minutes:4.1f} min  ·  '
                 f'{int(done * len(odo["time"])):5,d} scans placed by the odometry',
                 color=MUTED, fontsize=13, family='DejaVu Sans Mono')
        frames.save(fig)


def iter_scans(bag):
    """Yield (stamp s, N x 3 points) of every cloud of the bag, in order."""
    store = get_typestore(Stores.ROS2_HUMBLE)
    with Reader(bag) as reader:
        conns = [c for c in reader.connections if c.topic == '/velodyne_points']
        for conn, stamp, raw in reader.messages(connections=conns):
            msg = store.deserialize_cdr(raw, conn.msgtype)
            step = msg.point_step // 4
            yield stamp * 1e-9, np.frombuffer(msg.data, np.float32).reshape(-1, step)[:, :3]


def urban_pose(odo, stamp):
    """Return the rotation and position of the odometry output nearest a stamp."""
    i = int(np.argmin(np.abs(odo['time'] - stamp)))
    q = (odo['qx'][i], odo['qy'][i], odo['qz'][i], odo['qw'][i])
    return URBAN.quat_to_matrix(q), np.array([odo['x'][i], odo['y'][i], odo['z'][i]])


# --- 2. corridor ----------------------------------------------------------------------------


def translation_confirmed(rows):
    """Return the scans whose weak translation axis has held for CONFIRM_SCANS scans in a row."""
    out, run = [], 0
    for row in rows:
        run = run + 1 if row['t_weak'] == '1' else 0
        out.append(run >= DEGEN.CONFIRM_SCANS)
    return np.array(out)


def load_exp07(exp07_dir):
    """Return the exp07 odometry, its scans in the view frame and the check's columns."""
    odom = DEGEN.load_odometry(exp07_dir / 'odometry.npz')
    with open(exp07_dir / 'localizability.csv', newline='', encoding='utf-8') as f:
        rows = list(csv.DictReader(f))
    scans, positions = DEGEN.world_scans(odom)
    rot = DEGEN.view_rotation(positions)
    return {
        'ratio': np.array([float(r['t_ratio']) for r in rows]),
        'valid': np.array([int(float(r['t_valid'])) for r in rows]) > 0,
        'confirmed': translation_confirmed(rows),
        'tdir': np.array([[float(r[f't_dir{k}']) for k in range(3)] for r in rows]),
        'scans': scans, 'positions': positions, 'rot': rot,
        'z0': float(np.median(positions[:, 2])),
        'xy': (positions[:, :2] - positions[0, :2]) @ rot.T,
        'times': (odom['time_ns'] - odom['time_ns'][0]) * 1e-9,
    }


def band_view(data, points):
    """Points of a scan in the wall band, in the view frame (2D)."""
    z0 = data['z0']
    band = points[(points[:, 2] > z0 - 1.2) & (points[:, 2] < z0 + 1.2)]
    return (band[:, :2] - data['positions'][0, :2]) @ data['rot'].T


def draw_weak_arrows(ax, data, i, length, alpha):
    """Red double arrow along the confirmed weak translation axis, if it is horizontal."""
    d = data['rot'] @ data['tdir'][i, :2]
    if np.linalg.norm(d) <= 0.5:
        return
    d = d / np.linalg.norm(d) * length
    x, y = data['xy'][i]
    for s in (1, -1):
        ax.annotate('', xy=(x + s * d[0], y + s * d[1]), xytext=(x, y),
                    arrowprops={'arrowstyle': '-|>,head_width=0.5,head_length=0.9',
                                'color': BAD, 'lw': 3.5, 'alpha': alpha})


def draw_path(ax, data, i, lw=2.4):
    """Draw the walk so far, green where observed and red where a weak axis was confirmed."""
    xy, confirmed = data['xy'], data['confirmed']
    k = 1
    while k <= i:
        j = k
        while j + 1 <= i and confirmed[j + 1] == confirmed[k]:
            j += 1
        ax.plot(xy[k - 1:j + 1, 0], xy[k - 1:j + 1, 1], color=BAD if confirmed[k] else OK,
                lw=lw, solid_capstyle='round')
        k = j + 1


def vignette(fig, alpha):
    """Red glow at the frame's edges."""
    if alpha <= 0:
        return
    yy, xx = np.mgrid[-1:1:72j, -1:1:128j]
    r = np.sqrt((xx * 1.0) ** 2 + (yy * 1.0) ** 2)
    img = np.zeros((72, 128, 4))
    img[..., 0], img[..., 1], img[..., 2] = 1.0, 0.18, 0.25
    img[..., 3] = np.clip((r - 0.55) / 0.8, 0, 1) * alpha
    ax = fig.add_axes([0, 0, 1, 1])
    ax.imshow(img, extent=(0, 1, 0, 1), interpolation='bilinear', aspect='auto')
    ax.axis('off')


def health_hud(fig, ok, value, threshold, label):
    """Top-right monitor panel with one check."""
    color = OK if ok else BAD
    fig.text(0.965, 0.93, 'SLAM HEALTH', color=MUTED, fontsize=12, ha='right',
             family='DejaVu Sans Mono', fontweight='bold')
    fig.text(0.965, 0.885, ('\u25cf OK' if ok else '\u25cf DEGENERATE'), color=color,
             fontsize=20, ha='right', fontweight='bold', family='DejaVu Sans Mono')
    fig.text(0.965, 0.845, f'{label} {value:.3f}  (limit {threshold})', color=TEXT, fontsize=11,
             ha='right', family='DejaVu Sans Mono')


def hook(frames, data):
    """Cold open: follow the walk into the corridor until the check fires, then the title."""
    confirmed = data['confirmed']
    first = int(np.argmax(confirmed))
    scans, xy = data['scans'], data['xy']
    steps = list(range(0, first, 2)) + list(range(first, first + 45))
    cell = 0.1
    lo = xy.min(0) - 25.0
    hi = xy.max(0) + 25.0
    nx, ny = int((hi[0] - lo[0]) / cell) + 1, int((hi[1] - lo[1]) / cell) + 1
    counts = np.zeros((ny, nx), np.float32)
    added = 0
    for f, i in enumerate(steps):
        while added <= i:
            v = band_view(data, scans[added])
            ix = ((v[:, 0] - lo[0]) / cell).astype(int)
            iy = ((v[:, 1] - lo[1]) / cell).astype(int)
            ok = (ix >= 0) & (ix < nx) & (iy >= 0) & (iy < ny)
            np.add.at(counts, (iy[ok], ix[ok]), 1.0)
            added += 1
        fired = i >= first
        since = i - first
        fig = frames.new()
        ax = fig.add_axes([0, 0, 1, 1], facecolor=BG)
        ax.imshow(np.log1p(counts), origin='lower', extent=(lo[0], hi[0], lo[1], hi[1]),
                  cmap=MAP_CMAP, vmin=0, vmax=5.0, interpolation='bilinear')
        cur = band_view(data, scans[i])
        ax.scatter(cur[:, 0], cur[:, 1], s=4, c=BAD if fired else CYAN, lw=0, alpha=0.9)
        draw_path(ax, data, i, lw=3.5)
        ax.plot(*xy[i], 'o', ms=22, color=BAD if fired else OK, alpha=0.25)
        ax.plot(*xy[i], 'o', ms=9, color='white')
        if fired:
            draw_weak_arrows(ax, data, i, 9.0, 0.6 + 0.4 * np.cos(since * 0.6))
        half = 17.0
        ax.set_xlim(xy[i, 0] - half * 0.8, xy[i, 0] + half * 1.2)
        ax.set_ylim(xy[i, 1] - half * H / W, xy[i, 1] + half * H / W)
        ax.axis('off')
        if fired:
            vignette(fig, 0.75 * np.exp(-since / 10.0) * (0.6 + 0.4 * np.cos(since * 0.9)) + 0.15)
        health_hud(fig, not fired, data['ratio'][i], EXP07_THRESHOLD, 'translation obs.')
        if 0 <= since < 22:
            a = ease(since / 3) * (1 - ease((since - 17) / 5))
            fig.text(0.5, 0.2, 'DEGENERACY DETECTED', color=BAD, fontsize=44, ha='center',
                     fontweight='bold', alpha=a)
            fig.text(0.5, 0.13, 'walls, floor and ceiling do not pin motion along the corridor',
                     color=TEXT, fontsize=15, ha='center', alpha=a)
        ta = ease((since - 22) / 6)
        if ta > 0:
            fig.text(0.04, 0.2, 'FAILURE DETECTION', color=TEXT, fontsize=44,
                     fontweight='bold', alpha=ta)
            fig.text(0.04, 0.12, 'on real rosbags', color=CYAN, fontsize=30, fontweight='bold',
                     alpha=ta)
            fig.text(0.04, 0.07, 'lidarslam-ros2  \u00b7  RKO-LIO fork', color=MUTED,
                     fontsize=13, alpha=ta)
        fig.text(0.035, 0.93, 'HILTI 2022 exp07  \u00b7  real handheld recording', color=MUTED,
                 fontsize=12, family='DejaVu Sans Mono')
        frames.save(fig)


def corridor(frames, data, stride=12):
    """HILTI exp07: the whole walk, the corridor axis flagged as translation-weak."""
    ratio, valid, confirmed, tdir = data['ratio'], data['valid'], data['confirmed'], data['tdir']
    scans, positions, rot, z0, xy = (data['scans'], data['positions'], data['rot'], data['z0'],
                                     data['xy'])
    lo, hi = xy.min(0) - 6.0, xy.max(0) + 6.0
    width = hi[0] - lo[0]
    height = width * 0.50 / 0.93 * H / W
    mid = 0.5 * (lo[1] + hi[1])
    ylo, yhi = mid - height / 2, mid + height / 2
    cell = 0.12
    nx, ny = int(width / cell) + 1, int(height / cell) + 1
    counts = np.zeros((ny, nx), np.float32)
    times = data['times']
    n = len(scans)
    flagged_total = int(confirmed.sum())
    for i in range(0, n, stride):
        for j in range(max(0, i - stride + 1), i + 1):
            pts = scans[j]
            band = pts[(pts[:, 2] > z0 - 1.2) & (pts[:, 2] < z0 + 1.2)]
            v = (band[:, :2] - positions[0, :2]) @ rot.T
            ix = ((v[:, 0] - lo[0]) / cell).astype(int)
            iy = ((v[:, 1] - ylo) / cell).astype(int)
            ok = (ix >= 0) & (ix < nx) & (iy >= 0) & (iy < ny)
            np.add.at(counts, (iy[ok], ix[ok]), 1.0)
        fig = frames.new()
        ax = fig.add_axes([0.035, 0.30, 0.93, 0.50], facecolor=PANEL)
        ax.imshow(np.log1p(counts), origin='lower', extent=(lo[0], hi[0], ylo, yhi),
                  cmap=MAP_CMAP, vmin=0, vmax=5.0, interpolation='bilinear', aspect='auto')
        cur = (scans[i][(scans[i][:, 2] > z0 - 1.2) & (scans[i][:, 2] < z0 + 1.2)][:, :2]
               - positions[0, :2]) @ rot.T
        weak = confirmed[i]
        ax.scatter(cur[::2, 0], cur[::2, 1], s=3.0, c=BAD if weak else CYAN, lw=0, alpha=0.9)
        draw_path(ax, data, i)
        ax.plot(*xy[i], 'o', ms=16, color=BAD if weak else OK, alpha=0.25)
        ax.plot(*xy[i], 'o', ms=7, color='white')
        if weak:
            draw_weak_arrows(ax, data, i, 7.0, 0.55 + 0.45 * np.sin(i * 0.5))
        ax.set_xlim(lo[0], hi[0])
        ax.set_ylim(ylo, yhi)
        ax.axis('off')
        intro = ease(min(i / (stride * 4), 1.0))
        chapter_tag(fig, '01', 'A 100 m corridor',
                    'HILTI 2022 exp07  ·  handheld Hesai PandarXT-32  ·  real recording', intro)
        if weak:
            what = ('vertical motion' if abs(tdir[i, 2]) > 0.7 else
                    'motion along the red arrows')
            badge(fig, 0.035, 0.83, f'DEGENERATE  {what} is not observed', BAD)
        elif valid[i]:
            badge(fig, 0.035, 0.83, 'OBSERVED  every translation is constrained', OK)
        fig.text(0.965, 0.83, f't = {times[i]:5.1f} s', color=MUTED, fontsize=13, ha='right',
                 va='center', family='DejaVu Sans Mono')
        # Timeline of the weakest translation direction's information share.
        tx = fig.add_axes([0.035, 0.07, 0.93, 0.17], facecolor=PANEL)
        sel = valid & (np.arange(n) <= i)
        tx.semilogy(times[sel], ratio[sel], color=CYAN, lw=1.6)
        tx.axhline(EXP07_THRESHOLD, color=BAD, ls='--', lw=1.2)
        tx.fill_between(times, 1e-3, 1.0, where=confirmed & (np.arange(n) <= i), color=BAD,
                        alpha=0.22, lw=0)
        tx.set_xlim(0, times[-1])
        tx.set_ylim(3e-3, 0.4)
        tx.text(0.5, EXP07_THRESHOLD * 1.15, 'threshold 0.06', color=BAD, fontsize=10)
        tx.set_title('weakest translation direction, share of the information (log)',
                     color=TEXT, fontsize=12, loc='left')
        tx.tick_params(colors=MUTED, labelsize=9)
        for spine in tx.spines.values():
            spine.set_color('#243040')
        flagged = int(confirmed[:i + 1].sum())
        fig.text(0.965, 0.255, f'{flagged:4d} / {flagged_total} scans flagged', color=TEXT,
                 fontsize=12, ha='right', family='DejaVu Sans Mono')
        frames.save(fig)


# --- 3. traffic -----------------------------------------------------------------------------


def traffic(frames, bag, odometry_csv, gt_path, start=686.0, end=710.0, step=2):
    """UrbanNav: stopped at a junction, traffic moving beside the car, the check quiet."""
    odo = URBAN.read_odometry(odometry_csv)
    t0 = odo['time'][0]
    rel = odo['time'] - t0
    median = URBAN.rolling_median(odo['time'], odo['disagreement_m'])
    gt = np.loadtxt(gt_path)
    gt_t = gt[:, 0] - t0
    speed = np.r_[0.0, np.linalg.norm(np.diff(gt[:, 1:3], axis=0), axis=1) / np.diff(gt[:, 0])]
    scans = URBAN.read_scans(bag, t0 + start - 1.5, t0 + end)
    trail, history = [], []
    still_origin = None
    shown = 0
    for k, (stamp, points) in enumerate(scans):
        rt = stamp - t0
        r, t = urban_pose(odo, stamp)
        keep = (points[:, 2] > -1.2) & (points[:, 2] < 2.5)
        trail.append((points[keep][::3] @ r.T + t))
        trail = trail[-30:]
        history.append((rt, points))
        history = [(a, p) for a, p in history if rt - a <= 1.2]
        stopped = float(np.interp(rt, gt_t, speed)) < 0.15
        if stopped and still_origin is None:
            still_origin = t.copy()
        if rt < start or k % step:
            continue
        fig = frames.new()
        ax = fig.add_axes([0.0, 0.0, 1.0, 1.0], facecolor=BG)
        for age, pts in enumerate(reversed(trail[:-1])):
            uv, _ = URBAN.to_view(pts, r, t)
            ax.scatter(uv[:, 0], uv[:, 1], s=2.5, c='#6f8fa8', lw=0,
                       alpha=0.5 * (1 - age / 30))
        sector = URBAN.sector_of(points)
        view = np.stack([points[:, 1], -points[:, 0]], 1)
        for s in range(4):
            sel = np.where(keep & (sector == s))[0][::2]
            ax.scatter(view[sel, 0], view[sel, 1], s=9.0, c=URBAN.SECTOR_COLORS[s], lw=0)
        if stopped:
            old = [p for a, p in history if 0.8 <= rt - a <= 1.2]
            if old:
                for x, y in URBAN.moving_cells(old, points):
                    ax.add_patch(plt.Rectangle((y, -x - 0.5), 0.5, 0.5, fc='#ffffff40',
                                               ec='white', lw=0.6))
        ax.add_patch(plt.Rectangle((-2.3, -0.9), 4.6, 1.8, fc='white', ec='none'))
        ax.set_xlim(-19, 19)
        ax.set_ylim(-11.5, 9.9)
        ax.set_aspect('equal', adjustable='box')
        ax.axis('off')
        chapter_tag(fig, '02', 'Stopped at a junction',
                    'traffic moving beside the car  \u00b7  every 2nd scan', 1.0)
        i = int(np.searchsorted(rel, rt, side='right')) - 1
        value = median[i]
        warn = value >= SECTOR_THRESHOLD
        badge(fig, 0.035, 0.80, ('WARN' if warn else 'NO FALSE ALARM') +
              f'   sector check {value:.3f} m  (warns at {SECTOR_THRESHOLD} m)',
              BAD if warn else OK)
        fig.text(0.035, 0.735, 'white boxes: something moved there in the last second',
                 color=MUTED, fontsize=12)
        if stopped and still_origin is not None:
            drift = np.linalg.norm((t - still_origin)[:2]) * 100
            fig.text(0.965, 0.09, f'car stopped  ·  odometry moved {drift:4.1f} cm', color=TEXT,
                     fontsize=15, ha='right', family='DejaVu Sans Mono',
                     bbox={'boxstyle': 'round,pad=0.4', 'fc': '#1b2530', 'ec': 'none'})
        frames.save(fig)
        shown += 1


# --- 4. closing -----------------------------------------------------------------------------


def closing(frames, exp07_flagged, exp07_scans, urban_peak, seconds=6.0):
    """Measured numbers, appearing one by one."""
    lines = [
        ('Corridor (HILTI exp07)', f'{exp07_flagged} of {exp07_scans:,} scans flagged  ·  '
         'open site exp01: none', CYAN),
        ('Hong Kong traffic, 13 min', f'0 false alarms  ·  peak {urban_peak:.3f} m  <  '
         f'{SECTOR_THRESHOLD} m', OK),
        ('Not in these recordings', 'a vehicle dragging the odometry: shown in simulation',
         WARN),
    ]
    for f in range(int(seconds * FPS)):
        fig = frames.new()
        fig.text(0.08, 0.80, 'Tested on real data', color=TEXT, fontsize=30,
                 fontweight='bold', alpha=ease(f / 6))
        for k, (head, body, color) in enumerate(lines):
            a = ease((f - 6 - 6 * k) / 6)
            y = 0.62 - 0.14 * k
            fig.text(0.08, y, head, color=MUTED, fontsize=14, alpha=a)
            fig.text(0.08, y - 0.055, body, color=color, fontsize=20, fontweight='bold',
                     alpha=a)
        fig.text(0.08, 0.12, 'lidarslam-ros2  ·  docs/failure-detection.md', color=MUTED,
                 fontsize=13, alpha=ease((f - 30) / 6))
        frames.save(fig)


def main(argv=None):
    """Render all parts and encode the MP4 and a GIF of the cold open."""
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('--exp07', required=True, type=Path,
                        help='render_degeneracy_real_demo.py --out directory (with diagnostics)')
    parser.add_argument('--bag', required=True, help='UrbanNav bag (download_urbannav_hk.py)')
    parser.add_argument('--gt', required=True, help='UrbanNav gt_enu_tum.txt')
    parser.add_argument('--odometry', required=True, help='run_urbannav_odometry.py CSV')
    parser.add_argument('--out', required=True, type=Path)
    args = parser.parse_args(argv)
    args.out.mkdir(parents=True, exist_ok=True)
    frames = Frames(args.out / 'frames')
    exp07 = load_exp07(args.exp07)
    hook(frames, exp07)
    open_frames = frames.count
    corridor(frames, exp07)
    hk_overview(frames, args.bag, args.odometry)
    traffic(frames, args.bag, args.odometry, args.gt)
    with open(args.exp07 / 'localizability.csv', newline='', encoding='utf-8') as f:
        rows = list(csv.DictReader(f))
    odo = URBAN.read_odometry(args.odometry)
    peak = float(URBAN.rolling_median(odo['time'], odo['disagreement_m']).max())
    closing(frames, int(translation_confirmed(rows).sum()), len(rows), peak)
    ffmpeg = shutil.which('ffmpeg')
    pattern = str(frames.dir / 'frame_%04d.png')
    mp4 = args.out / 'real_data_failure_detection.mp4'
    subprocess.run([ffmpeg, '-y', '-loglevel', 'error', '-framerate', str(FPS), '-i', pattern,
                    '-c:v', 'libx264', '-pix_fmt', 'yuv420p', '-crf', '26', str(mp4)],
                   check=True)
    subprocess.run([ffmpeg, '-y', '-loglevel', 'error', '-framerate', str(FPS), '-i', pattern,
                    '-frames:v', str(open_frames), '-vf',
                    'fps=8,scale=720:-1:flags=lanczos,split[a][b];'
                    '[a]palettegen=max_colors=64[p];[b][p]paletteuse=dither=none',
                    str(args.out / 'real_data_failure_detection_open.gif')], check=True)
    print('wrote', mp4, frames.count, 'frames')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
