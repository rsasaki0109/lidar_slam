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


r"""Render the covariance estimation video as a contrast: a city street, then a metro tunnel.

Both parts are real recordings run through the RKO-LIO fork with
``point_to_plane_diagnostics=true``, so each scan's pose covariance is ``Sigma = H^-1`` of
the final point-to-plane ICP on world-aligned axes. The parts use the same colour scale:

1. UrbanNav-HK TST (car, Velodyne HDL-32E): buildings on every side, the ellipse stays
   nearly round and no scan is flagged degenerate.
2. GEODE ``tunnel4_beta`` (handheld, Ouster OS1-64): in the tunnel the ellipse stretches
   along the tunnel axis, the direction the tube's walls do not constrain, and the
   translation-observability check confirms it; at the station junction it turns round.

A closing card puts the two sets of numbers side by side. Inputs are two output
directories of ``render_degeneracy_real_demo.py`` (``--rko-param
point_to_plane_diagnostics=true --source covariance``)::

    python3 tools/readme_media/covariance_demo/render_covariance_contrast.py \
      --city /tmp/urbannav_cov --tunnel /tmp/geode_tunnel4_beta --out /tmp/covariance_contrast
"""

from __future__ import annotations

import argparse
import importlib.util
import shutil
import subprocess
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
SPEC = importlib.util.spec_from_file_location('cov', HERE / 'render_covariance_real_demo.py')
COV = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(COV)
PROMO = COV.PROMO
TEXT, MUTED, CYAN, OK, BAD = PROMO.TEXT, PROMO.MUTED, PROMO.CYAN, PROMO.OK, PROMO.BAD
FPS = PROMO.FPS
ease = PROMO.ease


def numbers(data, cov):
    """Return the median axis ratio, the long axis's angle to the motion and the flagged count."""
    moving = cov['moving']
    flagged = data['confirmed']
    angle_on = moving & flagged if (moving & flagged).any() else moving
    return {'ratio': float(np.median(cov['ratio'][moving])),
            'angle': float(np.median(cov['angle'][angle_on])),
            'flagged': int(flagged.sum()), 'scans': len(flagged)}


def closing(frames, city, tunnel, seconds=7.0):
    """Draw the numbers of the two parts side by side."""
    columns = [
        (0.08, 'CITY STREET', 'UrbanNav-HK, car', city, OK),
        (0.54, 'METRO TUNNEL', 'GEODE tunnel4_beta, handheld', tunnel, BAD),
    ]
    for f in range(int(seconds * FPS)):
        fig = frames.new()
        fig.text(0.08, 0.83, 'Same ICP, same covariance: the scene decides its shape',
                 color=TEXT, fontsize=26, fontweight='bold', alpha=ease(f / 6))
        for k, (x, title, sub, n, color) in enumerate(columns):
            a = ease((f - 6 - 8 * k) / 6)
            fig.text(x, 0.68, title, color=color, fontsize=20, fontweight='bold', alpha=a,
                     family='DejaVu Sans Mono')
            fig.text(x, 0.635, sub, color=MUTED, fontsize=12, alpha=a)
            fig.text(x, 0.50, f'{n["ratio"]:.1f} : 1', color=color, fontsize=40,
                     fontweight='bold', alpha=a, family='DejaVu Sans Mono')
            fig.text(x, 0.455, 'median ellipse long : short (moving)', color=TEXT, fontsize=13,
                     alpha=a)
            fig.text(x, 0.34, f'{n["flagged"]:,} / {n["scans"]:,}', color=color, fontsize=28,
                     fontweight='bold', alpha=a, family='DejaVu Sans Mono')
            fig.text(x, 0.30, 'scans confirmed degenerate', color=TEXT, fontsize=13, alpha=a)
        c = ease((f - 26) / 8)
        fig.text(0.54, 0.235, f'long axis {tunnel["angle"]:.0f}\u00b0 from the motion '
                 '(median, confirmed scans)', color=MUTED, fontsize=12, alpha=c)
        fig.text(0.08, 0.13, '\u03a3 = H\u207b\u00b9 from the point-to-plane residuals, every '
                 'scan  \u00b7  1\u03c3, relative scale  \u00b7  lidarslam-ros2, RKO-LIO fork',
                 color=MUTED, fontsize=12, alpha=c)
        frames.save(fig)


def main(argv=None):
    """Render both parts and the closing card; encode an MP4 and a GIF of the tunnel part."""
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('--city', required=True, type=Path, help='UrbanNav-HK run directory')
    parser.add_argument('--tunnel', required=True, type=Path, help='GEODE tunnel4_beta run')
    parser.add_argument('--city-scans', default='7150:7750')
    parser.add_argument('--tunnel-scans', default='0:1300')
    parser.add_argument('--out', required=True, type=Path)
    args = parser.parse_args(argv)
    args.out.mkdir(parents=True, exist_ok=True)
    COV.RATIO_RANGE[:] = [1.2, 3.0]
    frames = PROMO.Frames(args.out / 'frames')
    data, cov = COV.load_run(args.city, args.city_scans)
    COV.walk_frames(frames, data, cov, stride=4, view=40.0, cell=0.2, trail_every=30,
                    chapter=('01', 'City street', 'UrbanNav-HK TST  \u00b7  car  \u00b7  '
                             'Velodyne HDL-32E  \u00b7  real recording'),
                    intro_sub='city street vs metro tunnel, real rosbags')
    city = numbers(data, cov)
    del data, cov
    tunnel_start = frames.count
    data, cov = COV.load_run(args.tunnel, args.tunnel_scans)
    COV.walk_frames(frames, data, cov, stride=8, view=22.0, cell=0.1, trail_every=25,
                    intro=False,
                    chapter=('02', 'Metro tunnel', 'GEODE tunnel4_beta  \u00b7  handheld  '
                             '\u00b7  Ouster OS1-64  \u00b7  real recording'))
    tunnel = numbers(data, cov)
    del data, cov
    closing(frames, city, tunnel)
    print('city', city, 'tunnel', tunnel)
    ffmpeg = shutil.which('ffmpeg')
    pattern = str(frames.dir / 'frame_%04d.png')
    mp4 = args.out / 'covariance_estimation_real.mp4'
    subprocess.run([ffmpeg, '-y', '-loglevel', 'error', '-framerate', str(FPS), '-i', pattern,
                    '-c:v', 'libx264', '-pix_fmt', 'yuv420p', '-crf', '26', str(mp4)],
                   check=True)
    subprocess.run([ffmpeg, '-y', '-loglevel', 'error', '-framerate', str(FPS),
                    '-start_number', str(tunnel_start + 10), '-i', pattern, '-frames:v', '50',
                    '-vf', 'fps=6,scale=640:-1:flags=lanczos,split[a][b];'
                    '[a]palettegen=max_colors=48[p];[b][p]paletteuse=dither=none',
                    str(args.out / 'covariance_estimation_real.gif')], check=True)
    print('wrote', mp4, frames.count, 'frames')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
