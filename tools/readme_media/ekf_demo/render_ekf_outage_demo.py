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
#    copyright notice, this list of conditions and the following disclaimer
#    in the documentation and/or other materials provided with the distribution.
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
# LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY
# WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY
# OF SUCH DAMAGE.

"""Render the EKF outage video: one drive with a zero, a fixed and an ICP twist covariance.

Inputs: an output directory of ``scripts/evaluate_ekf_covariance.py`` run with ``--scale 0 1e-4``
(the filters' estimates and the odometry), one run with ``--constant-from`` another drive's
odometry and ``--scale 1e-4`` (the fixed covariance), the drive's bag from
``download_urbannav_hk.py`` for the street, and its ground truth. The panels follow the
ground-truth car, north up, and show the filter's position and its 95 % ellipse to scale.
The ICP's panel also shows the standard deviations of the velocity that the odometry reported
(median over 1 s).
``--lang ja`` writes Japanese captions.

    python3 tools/readme_media/ekf_demo/render_ekf_outage_demo.py --run /tmp/ekf_whampoa \
      --fixed-run /tmp/ekf_whampoa_fixed --bag ~/urbannav_wp/bag \
      --gt ~/urbannav_wp/gt_enu_tum.txt --out /tmp/ekf_outage.mp4
"""

import argparse
from pathlib import Path
import subprocess

import cv2
import numpy as np
from PIL import Image, ImageDraw, ImageFont
from rosbags.rosbag2 import Reader
from rosbags.typesys import get_typestore, Stores

W, H, FPS = 1920, 1080, 30
PANEL_W, TOP, BOTTOM = 628, 164, 166
PANEL_H = H - TOP - BOTTOM
CHI2 = 5.991  # 95 %, 2D
BG, WHITE, MUTED = (14, 17, 23), (240, 243, 248), (150, 160, 175)
NAMES = ('zero', 'fixed', 'icp')
OK, BAD, FIX = (64, 214, 140), (255, 84, 84), (90, 170, 255)
TEXTS = {
    'en': {
        'font': '/usr/share/fonts/opentype/inter/InterDisplay-Bold.otf',
        'title': 'LiDAR SLAM that reports its own uncertainty, every scan',
        'head': 'GPS is cut for 30 s: which velocity covariance keeps the EKF honest?',
        'output': 'LiDAR odometry output', 'fwd': 'forward', 'side': 'sideways',
        'zero': 'Zero (default)', 'fixed': 'Fixed, tuned elsewhere', 'icp': 'From LiDAR (ICP)',
        'on': 'Position fixes: ON', 'off': 'Position fixes: LOST  {:.0f} s',
        'in': 'inside', 'out': 'OUTSIDE', 'error': 'Error {:.1f} m',
        'legend': 'white: true position    ellipse: where the filter is 95 % sure it is',
        'note': 'Real drive (UrbanNav-HK Whampoa, LiDAR + IMU), simulated position fixes. '
                'The minute where the ICP helped most, {:.0f}x speed',
        'end': 'True position inside the 95 % ellipse',
        'sub': '28-31 s after the last fix, whole 20 min drive, {} samples. Ideal: 95 %',
        'foot': 'What matters is a covariance of the right size: '
                'a fixed one does almost as well.'},
    'ja': {
        'font': '/usr/share/fonts/opentype/ipafont-gothic/ipagp.ttf',
        'title': 'LiDAR SLAMが、自分の不確かさを毎スキャン出力する',
        'head': 'GPSが30秒途切れる。EKFに渡す速度の共分散で、何が変わる？',
        'output': 'LiDARオドメトリの出力', 'fwd': '前後', 'side': '左右',
        'zero': 'ゼロ（デフォルト）', 'fixed': '固定値（別の走行で調整）', 'icp': 'LiDARが出力（ICP）',
        'on': '測位：受信中', 'off': '測位：途絶  {:.0f} 秒',
        'in': '範囲内', 'out': '範囲の外！', 'error': 'ズレ {:.1f} m',
        'legend': '白：本当の位置　　楕円：EKFが「95%ここにいる」と考える範囲',
        'note': 'UrbanNav-HK Whampoa の実走行（LiDAR+IMU）、測位は模擬。ICP推定に最も有利だった1分の例、{:.0f}倍速',
        'end': '本当の位置が95%の楕円に入っていた割合',
        'sub': '測位が止まって28〜31秒後、20分の走行全体（{}サンプル）。理想は95%',
        'foot': '大事なのは、適切な大きさの共分散を入れること。固定値でもほぼ同じ。'},
}


def text(draw, xy, string, size, color, font, anchor='la', alpha=1.0):
    """Draw text, thickened when the font has no bold face."""
    face = ImageFont.truetype(font, size)
    color = tuple(int(b + (c - b) * alpha) for c, b in zip(color, BG))
    stroke = max(1, size // 48) if 'ipag' in font else 0
    draw.text(xy, string, font=face, fill=color, anchor=anchor, stroke_width=stroke,
              stroke_fill=color)


def scans(bag, start_ns, end_ns):
    """Yield (stamp, points) of the bag's scans in a time range."""
    store = get_typestore(Stores.ROS2_HUMBLE)
    with Reader(bag) as reader:
        wanted = [c for c in reader.connections if c.topic == '/velodyne_points']
        for c, stamp, raw in reader.messages(wanted, start=start_ns, stop=end_ns):
            cloud = store.deserialize_cdr(raw, c.msgtype)
            yield stamp, np.frombuffer(cloud.data, '<f4').reshape(-1, 5)[:, :4]


def rotation(q):
    """Rotation matrices of quaternions (x, y, z, w)."""
    x, y, z, w = q.T
    return np.stack([1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w),
                     2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w),
                     2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
                    1).reshape(-1, 3, 3)


def street(args, odom, truth, low, high, cell):
    """Top view of the scans, placed by the odometry fitted to the ground truth on this stretch."""
    t = (odom['time_ns'] - odom['time_ns'][0]) * 1e-9
    sel = (t > low) & (t < high)
    a, b = odom['pose'][sel, :2], truth(t[sel])
    ca, cb = a.mean(0), b.mean(0)
    u, v = a - ca, b - cb
    yaw = np.arctan2(np.sum(u[:, 0] * v[:, 1] - u[:, 1] * v[:, 0]), np.sum(u * v))
    turn = np.array([[np.cos(yaw), -np.sin(yaw)], [np.sin(yaw), np.cos(yaw)]])
    origin = b.min(0) - 60
    shape = np.ceil((b.max(0) + 60 - origin) / cell).astype(int)
    height = np.full(shape[0] * shape[1], -9.0, np.float32)
    hits = np.zeros(shape[0] * shape[1], np.float32)
    poses = rotation(odom['pose'][:, 3:7])
    stamps = odom['time_ns']
    for stamp, p in scans(args.bag, int(stamps[0] + low * 1e9), int(stamps[0] + high * 1e9)):
        i = int(np.argmin(np.abs(stamps - stamp)))
        r = np.linalg.norm(p[:, :2], axis=1)
        p = p[(r > 3.0) & (r < 45) & (p[:, 2] > -2.6) & (p[:, 2] < 12)]
        world = (p[:, :3] @ poses[i].T)[:, :2] + odom['pose'][i, :2]
        g = ((world - ca) @ turn.T + cb - origin) / cell
        k = g.astype(int)
        good = ((k >= 0) & (k < shape)).all(1)
        k = k[good, 0] * shape[1] + k[good, 1]
        np.maximum.at(height, k, p[good, 2])
        np.add.at(hits, k, 1.0)
    image = np.zeros((shape[1], shape[0], 3), np.float32)
    level = np.clip((height.reshape(shape).T + 2.2) / 8, 0, 1)
    dense = np.clip(np.log1p(hits.reshape(shape).T) / 3.5, 0, 1)
    ground, wall = np.array([42, 52, 70.0]), np.array([120, 160, 215.0])
    image = (ground + (wall - ground) * np.sqrt(level)[..., None]) * dense[..., None]
    return np.maximum(image, np.array(BG, np.float32)).astype(np.uint8), origin


class Run:
    """One filter's estimates, interpolated in time."""

    def __init__(self, path):
        with np.load(path) as z:
            self.t, self.p, self.c = z['time_s'], z['position'][:, :2], z['covariance'][:, :2, :2]
            self.fix = z['fix_s']

    def at(self, s):
        """Position and covariance at time s."""
        p = np.array([np.interp(s, self.t, self.p[:, k]) for k in (0, 1)])
        return p, self.c[min(int(np.searchsorted(self.t, s)), len(self.t) - 1)]


def coverage(run_dir, scale, gt_s, gt_p):
    """Share of the ground truth in the 95 % ellipse 28-31 s after a fix, over all runs."""
    inside = []
    for path in sorted(run_dir.glob(f'ekf_{scale:g}_*.npz')):
        run = Run(path)
        for s, p in zip(gt_s, gt_p):
            if s <= 60 or s >= run.t[-1]:
                continue
            since = s - run.fix[run.fix <= s][-1]
            if 28 <= since < 31:
                q, c = run.at(s)
                inside.append((p - q) @ np.linalg.solve(c, p - q) < CHI2)
    return float(np.mean(inside)), len(inside)


def panel(image, origin, cell, view, run, truth, s, since, heading):
    """One panel: the street, the car, the filter's trail and ellipse."""
    car = truth(np.array([s]))[0]
    zoom = PANEL_H / view
    shift = np.array([PANEL_W / 2, PANEL_H / 2])

    def px(p):
        d = (np.atleast_2d(p) - car) * zoom
        return np.stack([d[:, 0], -d[:, 1]], 1) + shift

    m = np.array([[cell * zoom, 0, *(px(origin)[0][:1])], [0, -cell * zoom, px(origin)[0][1]]])
    out = cv2.warpAffine(image, m, (PANEL_W, PANEL_H), flags=cv2.INTER_LINEAR, borderValue=BG)
    est, cov = run.at(s)
    inside = (car - est) @ np.linalg.solve(cov, car - est) < CHI2
    color = OK if inside else BAD
    back = np.append(np.arange(max(s - 14, 0), s, 0.1), s)

    def line(points, c, width):
        cv2.polylines(out, [np.round(px(points) * 8).astype(int)], False, c, width, cv2.LINE_AA, 3)

    line(truth(back), WHITE, 3)
    line(np.array([run.at(x)[0] for x in back]), color, 4)
    if since < 1.0:  # a fix has just arrived
        r = int(20 + 90 * (since % 1.0))
        cv2.circle(out, tuple(int(v) for v in px(car)[0]), r, FIX, 3, cv2.LINE_AA)
    values, vectors = np.linalg.eigh(cov)
    ring = np.linspace(0, 2 * np.pi, 90)
    circle = np.stack([np.cos(ring), np.sin(ring)], 1)
    ellipse = est + (circle * np.sqrt(values * CHI2)) @ vectors.T
    corners = np.round(px(ellipse) * 8).astype(int)
    shade = out.copy()
    cv2.fillPoly(shade, [corners], color, cv2.LINE_AA, 3)
    out = cv2.addWeighted(shade, 0.32, out, 0.68, 0)
    cv2.polylines(out, [corners], True, color, 4, cv2.LINE_AA, 3)
    c, n = np.cos(heading), np.sin(heading)
    box = np.array([[2.2, 0], [1.4, 0.9], [-2.2, 0.9], [-2.2, -0.9], [1.4, -0.9]])
    box = car + box @ np.array([[c, n], [-n, c]])
    cv2.polylines(out, [np.round(px(box) * 8).astype(int)], True, WHITE, 3, cv2.LINE_AA, 3)
    for p, f in ((car, WHITE), (est, color)):
        q = tuple(int(v) for v in px(p)[0])
        cv2.circle(out, q, 11, BG, -1, cv2.LINE_AA)
        cv2.circle(out, q, 8, f, -1, cv2.LINE_AA)
    return out, inside, float(np.linalg.norm(car - est))


def main():
    """Render the frames and encode them."""
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('--run', required=True, type=Path)
    parser.add_argument('--fixed-run', required=True, type=Path)
    parser.add_argument('--bag', required=True, type=Path)
    parser.add_argument('--gt', required=True, type=Path)
    parser.add_argument('--out', required=True, type=Path)
    parser.add_argument('--phase', default='45', help='the outage phase to show')
    parser.add_argument('--outage', type=float, default=224.0, help='time of its last fix (s)')
    parser.add_argument('--speed', type=float, default=3.0)
    parser.add_argument('--view', type=float, default=22.0, help='panel height (m)')
    parser.add_argument('--scale', type=float, default=1e-4)
    parser.add_argument('--lang', choices=sorted(TEXTS), default='en')
    parser.add_argument('--still', type=float, nargs='*', help='write PNGs at these video times')
    args = parser.parse_args()
    words = TEXTS[args.lang]
    font = words['font']
    with np.load(args.run / 'odometry_twist.npz') as z:
        odom = {k: z[k] for k in ('time_ns', 'pose', 'twist', 'twist_covariance')}
    odom_s = (odom['time_ns'] - odom['time_ns'][0]) * 1e-9
    # forward is x or y, depending on how the LiDAR is mounted (y on the UrbanNav car)
    forward = int(np.argmax(np.median(np.abs(odom['twist'][:, :2]), axis=0)))
    axes = [forward, 1 - forward]
    var = odom['twist_covariance'].reshape(-1, 6, 6)[:, axes, axes] * args.scale
    gt = np.loadtxt(args.gt)
    gt_s = (np.round(gt[:, 0] * 1e9).astype(np.int64) - odom['time_ns'][0]) * 1e-9

    def truth(s):
        return np.stack([np.interp(s, gt_s, gt[:, k]) for k in (1, 2)], 1)

    sources = ((args.run, 0), (args.fixed_run, args.scale), (args.run, args.scale))
    runs = [Run(d / f'ekf_{v:g}_{args.phase}.npz') for d, v in sources]
    shares = [coverage(d, v, gt_s, gt[:, 1:3]) for d, v in sources]
    print('inside, whole drive:', shares)
    last = runs[1].fix[np.argmin(np.abs(runs[1].fix - args.outage))]
    after = runs[1].fix[runs[1].fix > last + 5][0]
    begin, end = last - 3.0, after + 3.0
    cell = 0.1
    image, origin = street(args, odom, truth, begin - 4, end + 1, cell)
    teaser = int(1.5 * FPS)  # the outage's last seconds first, then from the start
    drive = teaser + int((end - begin) / args.speed * FPS)
    total = drive + int(5.5 * FPS)
    encoder = None if args.still else subprocess.Popen(
        ['ffmpeg', '-y', '-loglevel', 'error', '-f', 'rawvideo', '-pix_fmt', 'rgb24', '-s',
         f'{W}x{H}', '-r', str(FPS), '-i', '-', '-c:v', 'libx264', '-pix_fmt', 'yuv420p',
         '-crf', '20', '-movflags', '+faststart', str(args.out)], stdin=subprocess.PIPE)
    chosen = [int(x * FPS) for x in args.still] if args.still else range(total)
    for f in chosen:
        s = min(begin + (f - teaser) / FPS * args.speed, end)
        if f < teaser:
            s = last + 26.0 + f / FPS * args.speed
        since = s - runs[1].fix[runs[1].fix <= s][-1]
        lost = last + 1.0 < s < after
        ahead = truth(np.array([s - 0.5, s + 0.5]))
        heading = np.arctan2(*(ahead[1] - ahead[0])[::-1])
        frame = np.empty((H, W, 3), np.uint8)
        frame[:] = BG
        states = []
        for k, run in enumerate(runs):
            view, inside, error = panel(image, origin, cell, args.view, run, truth, s, since,
                                        heading)
            x = k * (W - PANEL_W) // (len(runs) - 1)
            frame[TOP:TOP + PANEL_H, x:x + PANEL_W] = view
            states.append((x, inside, error))
        fade = np.clip((f - drive) / (0.4 * FPS), 0, 1)
        if fade > 0:
            dark = np.full_like(frame, BG)
            frame = cv2.addWeighted(frame, 1 - 0.93 * fade, dark, 0.93 * fade, 0)
        cut = np.clip(abs(f - teaser) / (0.2 * FPS), 0, 1)
        if cut < 1:
            frame = cv2.addWeighted(frame, cut, np.full_like(frame, BG), 1 - cut, 0)
        pil = Image.fromarray(frame)
        draw = ImageDraw.Draw(pil)
        if fade < 0.5:
            text(draw, (W // 2, 34), words['title'], 46, WHITE, font, 'mm')
            text(draw, (W // 2, 88), words['head'], 30, MUTED, font, 'mm')
            status = words['off'].format(s - last) if lost else words['on']
            text(draw, (W // 2, H - 128), status, 46, BAD if lost else FIX, font, 'mm')
            text(draw, (W // 2, H - 74), words['legend'], 31, WHITE, font, 'mm')
            text(draw, (W // 2, H - 28), words['note'].format(args.speed), 25, MUTED, font, 'mm')
            for (x, inside, error), name in zip(states, NAMES):
                color = OK if inside else BAD
                text(draw, (x + PANEL_W // 2, 134), words[name], 36, WHITE, font, 'mm')
                draw.rectangle([x, TOP, x + PANEL_W - 1, TOP + PANEL_H - 1], outline=color,
                               width=5)
                label = words['in'] if inside else words['out']
                text(draw, (x + 26, TOP + 26), label, 52, color, font)
                text(draw, (x + PANEL_W - 26, TOP + 32), words['error'].format(error), 38, WHITE,
                     font, 'ra')
            near = np.abs(odom_s - s) < 0.5
            along, across = np.sqrt(np.median(var[near], 0))
            x0, y0 = states[2][0] + 14, TOP + PANEL_H - 164
            draw.rounded_rectangle([x0, y0, x0 + 600, y0 + 150], 14, fill=(20, 26, 36),
                                   outline=FIX, width=3)
            cx, cy, z = x0 + 85, y0 + 75, 90
            draw.ellipse([cx - across * z, cy - along * z, cx + across * z, cy + along * z],
                         fill=(35, 75, 125), outline=FIX, width=3)
            draw.polygon([(cx, cy - 9), (cx - 6, cy + 7), (cx + 6, cy + 7)], fill=WHITE)
            text(draw, (x0 + 180, y0 + 14), words['output'], 28, FIX, font)
            for row, (name, v) in enumerate(((words['fwd'], along), (words['side'], across))):
                text(draw, (x0 + 180, y0 + 58 + 42 * row), name, 32, WHITE, font)
                text(draw, (x0 + 580, y0 + 58 + 42 * row), f'± {v:.2f} m/s', 34, WHITE, font, 'ra')
        else:
            a = (fade - 0.5) * 2
            text(draw, (W // 2, 190), words['end'], 58, WHITE, font, 'mm', a)
            for x, (share, _), color, name in zip((W // 6, W // 2, 5 * W // 6), shares,
                                                  (BAD, OK, OK), NAMES):
                text(draw, (x, 500), f'{100 * share:.0f} %', 190, color, font, 'mm', a)
                text(draw, (x, 670), words[name], 40, WHITE, font, 'mm', a)
            text(draw, (W // 2, 820), words['sub'].format(shares[0][1]), 34, MUTED, font, 'mm', a)
            text(draw, (W // 2, 940), words['foot'], 38, WHITE, font, 'mm', a)
        if args.still:
            pil.save(args.out.with_name(f'{args.out.stem}_{f / FPS:g}.png'))
        else:
            encoder.stdin.write(np.asarray(pil).tobytes())
    if encoder:
        encoder.stdin.close()
        if encoder.wait():
            raise SystemExit('ffmpeg failed')
        print('wrote', args.out, f'{total / FPS:.1f} s')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
