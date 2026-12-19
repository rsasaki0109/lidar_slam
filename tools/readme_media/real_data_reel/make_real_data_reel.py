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

r"""Join the real-rosbag failure detection clips into one video.

Two clips, both rendered from real recordings by their own scripts:

1. ``degeneracy_eigen_real_exp07.mp4``: eigenvalue degeneracy detection on HILTI 2022
   ``exp07_long_corridor`` (``tools/readme_media/degeneracy_demo/render_degeneracy_real_demo.py``
   with ``--rko-param point_to_plane_diagnostics=true --source covariance``), played at
   ``--exp07-speed``.
2. ``urbannav_sector_check_demo.mp4``: the sector consistency check in Hong Kong traffic
   (``tools/readme_media/urbannav_demo/render_urbannav_sector_demo.py``).

Between them go title cards, and a closing card with what each clip shows and what no real
recording here shows. Needs matplotlib and ffmpeg::

    python3 tools/readme_media/real_data_reel/make_real_data_reel.py \
      --exp07 /tmp/exp07_demo/degeneracy_eigen_real_exp07.mp4 \
      --urbannav /tmp/urbannav_demo/urbannav_sector_check_demo.mp4 --out /tmp/reel
"""

from __future__ import annotations

import argparse
import shutil
import subprocess
from pathlib import Path

import matplotlib.pyplot as plt

BG = '#0f1419'
TEXT = '#e6edf3'
MUTED = '#8b98a5'
ACCENT = '#3ddc97'
WARN = '#ff8a5b'
SIZE = (12.8, 7.2)
FPS = 10


def card(path, lines):
    """Write a 1280x720 text card: list of (text, fontsize, color, weight)."""
    fig = plt.figure(figsize=SIZE, dpi=100, facecolor=BG)
    y = 0.5 + 0.05 * (len(lines) - 1)
    for text, fontsize, color, weight in lines:
        fig.text(0.5, y, text, ha='center', va='center', fontsize=fontsize, color=color,
                 fontweight=weight)
        y -= 0.10
    fig.savefig(path, facecolor=BG)
    plt.close(fig)


CARDS = {
    'title': (3.0, [
        ('Failure detection on real rosbags', 30, TEXT, 'bold'),
        ('lidarslam-ros2  ·  RKO-LIO fork', 16, MUTED, 'normal'),
        ('Every clip is a real recording; every number on screen comes from it', 14, MUTED,
         'normal')]),
    'exp07': (3.5, [
        ('1  ·  A long corridor', 26, TEXT, 'bold'),
        ('HILTI 2022 exp07  ·  Hesai PandarXT-32, handheld', 15, MUTED, 'normal'),
        ('Walls, floor and ceiling say nothing about motion along the corridor:', 15, TEXT,
         'normal'),
        ("the eigenvalues of each scan's point-to-plane Hessian flag that axis", 15, TEXT,
         'normal'),
        ('(played at 2x)', 12, MUTED, 'normal')]),
    'urbannav': (3.5, [
        ('2  ·  Hong Kong traffic', 26, TEXT, 'bold'),
        ('UrbanNav-HK TST  ·  Velodyne HDL-32E + Xsens IMU, a car', 15, MUTED, 'normal'),
        ('The sector consistency check watches for a moving vehicle', 15, TEXT, 'normal'),
        ('pulling the registration. Does it cry wolf in real traffic?', 15, TEXT, 'normal')]),
    'end': (6.0, [
        ('What the real recordings show', 24, TEXT, 'bold'),
        ('exp07 corridor: 700 of 1,321 scans confirmed translation-weak; '
         'exp01 (open site): none', 14, ACCENT, 'normal'),
        ('UrbanNav, 13 min of traffic: no sector warning, poses unchanged with the rejection on',
         14, ACCENT, 'normal'),
        ('Not shown: a real vehicle dragging the odometry. None of these recordings has one;',
         14, WARN, 'normal'),
        ('that failure and its fix are shown in simulation (truck_failure_demo.mp4)', 14, WARN,
         'normal'),
        ('docs/failure-detection.md  ·  docs/degeneracy-guide.md', 12, MUTED, 'normal')]),
}


def main(argv=None):
    """Write the cards and join everything into real_data_failure_detection.mp4."""
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('--exp07', required=True, type=Path)
    parser.add_argument('--urbannav', required=True, type=Path)
    parser.add_argument('--exp07-speed', type=float, default=2.0)
    parser.add_argument('--out', required=True, type=Path)
    args = parser.parse_args(argv)
    ffmpeg = shutil.which('ffmpeg')
    if ffmpeg is None:
        raise SystemExit('ffmpeg not found')
    args.out.mkdir(parents=True, exist_ok=True)
    inputs = []
    for name, (seconds, lines) in CARDS.items():
        path = args.out / f'card_{name}.png'
        card(path, lines)
        inputs.append(('card', path, seconds))
    order = [inputs[0], inputs[1], ('clip', args.exp07, args.exp07_speed), inputs[2],
             ('clip', args.urbannav, 1.0), inputs[3]]
    cmd = [ffmpeg, '-y', '-loglevel', 'error']
    filters = []
    for k, (kind, path, value) in enumerate(order):
        if kind == 'card':
            cmd += ['-loop', '1', '-framerate', str(FPS), '-t', str(value), '-i', str(path)]
            filters.append(f'[{k}:v]scale=1280:720,fps={FPS},format=yuv420p,setsar=1[v{k}]')
        else:
            cmd += ['-i', str(path)]
            filters.append(f'[{k}:v]setpts=PTS/{value},scale=1280:720,fps={FPS},'
                           f'format=yuv420p,setsar=1[v{k}]')
    joined = ''.join(f'[v{k}]' for k in range(len(order)))
    filters.append(f'{joined}concat=n={len(order)}:v=1:a=0[out]')
    out = args.out / 'real_data_failure_detection.mp4'
    cmd += ['-filter_complex', ';'.join(filters), '-map', '[out]', '-c:v', 'libx264',
            '-crf', '28', '-pix_fmt', 'yuv420p', str(out)]
    subprocess.run(cmd, check=True)
    print('wrote', out)
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
