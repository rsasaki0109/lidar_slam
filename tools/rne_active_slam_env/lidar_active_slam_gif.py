#!/usr/bin/env python3
"""GIF of LiDAR active SLAM: what the Mid-360 returns now, and the map the robot builds from it.

Input: a run_closed_loop.py run made with ``--dump DIR``. Left panel: the latest scans (the
last few frames, put in the current sensor frame by the odometry), seen from just behind and
above the sensor and coloured by range. Right panel: the explorer's grid as the robot holds it
(free dark blue, occupied white), the frontiers (orange), the goal it chose (pink) and its
path (yellow), the map points accumulated from the scans at the estimated poses (cyan) and
this frame's returns (bright). All of it is in the odometry frame: the robot's own view.

  lidar_active_slam_gif.py DUMP_DIR OUT.gif [--place room] [--size 480x360] [--ms 120]
      [--accumulate 4] [--hold 14]
"""

from __future__ import annotations

import argparse
import glob
import json
import math
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw, ImageFont

SENSOR_HEIGHT_M = 0.5  # run_closed_loop.py

parser = argparse.ArgumentParser()
parser.add_argument('dump', type=Path)
parser.add_argument('out', type=Path)
parser.add_argument('--place', default='room')
parser.add_argument('--size', default='480x360')
parser.add_argument('--ms', type=int, default=120)
parser.add_argument('--accumulate', type=int, default=10, help='scans shown on the left')
parser.add_argument('--hold', type=int, default=14, help='frames held at the end')
parser.add_argument('--margin', type=float, default=0.8)
args = parser.parse_args()
PW, PH = (int(v) for v in args.size.split('x'))
steps = [json.loads(line) for line in open(args.dump / 'steps.jsonl')]

try:
    FONT = ImageFont.truetype('/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf', 16)
    SMALL = ImageFont.truetype('/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf', 13)
except OSError:
    FONT = SMALL = ImageFont.load_default()

ORANGE, PINK, YELLOW = (255, 150, 30), (255, 40, 200), (255, 225, 60)
CYAN, RED, WHITE, GREEN = (80, 210, 235), (235, 40, 40), (255, 255, 255), (120, 255, 140)
KEY_COLOURS = [PINK, RED, ORANGE, YELLOW, CYAN, WHITE, GREEN, (255, 200, 90)]


def turbo(x: np.ndarray) -> np.ndarray:
    """Google's Turbo colormap (polynomial fit), x in [0, 1] -> uint8 RGB."""
    x = np.clip(x, 0.0, 1.0)[:, None]
    c = np.array([[0.13572138, 4.61539260, -42.66032258, 132.13108234, -152.94239396, 59.28637943],
                  [0.09140261, 2.19418839, 4.84296658, -14.18503333, 4.27729857, 2.82956604],
                  [0.10667330, 12.64194608, -60.58204836, 110.36276771, -89.90310912,
                   27.34824973]])
    powers = np.hstack([x ** i for i in range(6)])
    return (np.clip(powers @ c.T, 0, 1) * 255).astype(np.uint8)


def pose_of(st: dict) -> tuple[float, float, float]:
    return tuple(st['est'])


def to_world(points: np.ndarray, pose: tuple[float, float, float]) -> np.ndarray:
    x, y, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    return np.stack([x + c * points[:, 0] - s * points[:, 1],
                     y + s * points[:, 0] + c * points[:, 1], points[:, 2]], 1)


def scan(frame: int) -> np.ndarray:
    return np.load(args.dump / f'scan_{frame:05d}.npy')


# ------------------------------------------------------------------ left: the LiDAR's view

CAM_BACK, CAM_UP, CAM_PITCH, HFOV = 3.2, 2.3, math.radians(34), math.radians(84)
CEILING_CUT = 1.75  # [m] above the floor: cut away, so the room reads from above
FOCAL = (PW / 2) / math.tan(HFOV / 2)


def lidar_view(st: dict, history: list[dict]) -> Image.Image:
    pose = pose_of(st)
    pts = []
    for old in history:
        w = to_world(scan(old['frame']), pose_of(old))
        # into the current sensor frame
        x, y, yaw = pose
        c, s = math.cos(yaw), math.sin(yaw)
        dx, dy = w[:, 0] - x, w[:, 1] - y
        pts.append(np.stack([c * dx + s * dy, -s * dx + c * dy, w[:, 2]], 1))
    p = np.concatenate(pts)
    height = p[:, 2] + SENSOR_HEIGHT_M
    p = p[height < CEILING_CUT]
    height = height[height < CEILING_CUT]
    # camera: behind and above the sensor, pitched down; looks along +x
    cx, cz = p[:, 0] + CAM_BACK, p[:, 2] - CAM_UP
    cp, sp = math.cos(CAM_PITCH), math.sin(CAM_PITCH)
    depth = cp * cx - sp * cz
    up = sp * cx + cp * cz
    ok = depth > 0.15
    u = PW / 2 - FOCAL * p[ok, 1] / depth[ok]
    v = PH / 2 - FOCAL * up[ok] / depth[ok]
    d, r = depth[ok], height[ok]
    inside = (u >= 0) & (u < PW - 1) & (v >= 0) & (v < PH - 1)
    u, v, d, r = u[inside].astype(int), v[inside].astype(int), d[inside], r[inside]
    order = np.argsort(-d)  # far first, near overwrites
    u, v, d, r = u[order], v[order], d[order], r[order]
    colour = turbo(0.08 + 0.9 * np.clip(r / CEILING_CUT, 0, 1))
    img = np.zeros((PH, PW, 3), np.uint8)
    grad = np.linspace(10, 22, PH).astype(np.uint8)[:, None]
    img[:] = np.stack([grad, grad, grad + 4], 2)
    size = np.where(d < 5.0, 2, 1)
    for du in range(2):
        for dv in range(2):
            m = (size > 1) | ((du == 0) & (dv == 0))
            img[v[m] + dv, u[m] + du] = colour[m]
    out = Image.fromarray(img)
    draw = ImageDraw.Draw(out, 'RGBA')
    # the robot's Mid-360, where the camera sees it
    def project(x, y, z):
        cx_, cz_ = x + CAM_BACK, z - CAM_UP
        dd, uu = cp * cx_ - sp * cz_, sp * cx_ + cp * cz_
        return PW / 2 - FOCAL * y / dd, PH / 2 - FOCAL * uu / dd
    base = [project(0.25 * math.cos(a), 0.25 * math.sin(a), -SENSOR_HEIGHT_M + 0.1)
            for a in np.linspace(0, math.tau, 24)]
    draw.polygon(base, fill=(40, 40, 46, 255), outline=(200, 200, 210, 255))
    mx, my = project(0, 0, -SENSOR_HEIGHT_M + 0.1)
    sx, sy = project(0, 0, 0)
    draw.line([(mx, my), (sx, sy)], fill=(200, 200, 210, 255), width=3)
    draw.ellipse([sx - 6, sy - 6, sx + 6, sy + 6], fill=(30, 30, 34, 255),
                 outline=CYAN + (255,), width=2)
    hx, hy = project(0.45, 0, -SENSOR_HEIGHT_M + 0.1)
    draw.line([(mx, my), (hx, hy)], fill=RED + (255,), width=3)
    draw.rectangle([0, 0, PW, 50], fill=(10, 11, 15, 170))
    draw.text((10, 8), 'robot LiDAR: no map, no goals', font=FONT, fill=WHITE)
    draw.text((10, 30), f'Mid-360, last {len(history)} scans, ceiling cut away, '
              'colour = height', font=SMALL, fill=(210, 210, 210))
    draw.text((10, PH - 24), f"t = {st['t']:4.1f} s", font=SMALL, fill=(230, 230, 230))
    # range legend
    bar = turbo(0.08 + 0.9 * np.linspace(0, 1, 120))
    for i, c in enumerate(bar):
        draw.line([(PW - 140 + i, PH - 18), (PW - 140 + i, PH - 10)], fill=tuple(c) + (255,))
    draw.text((PW - 140, PH - 34), 'floor', font=SMALL, fill=(210, 210, 210))
    draw.text((PW - 52, PH - 34), f'{CEILING_CUT:.1f} m', font=SMALL, fill=(210, 210, 210))
    return out


# ------------------------------------------------------------------ right: the robot's map

grids = {}
for path in glob.glob(str(args.dump / 'grid_*.json')):
    frame = int(Path(path).stem[5:])
    meta = json.loads(Path(path).read_text())
    cells = np.fromfile(args.dump / f'grid_{frame:05d}.bin', dtype=np.uint8).reshape(
        meta['height'], meta['width'])
    grids[frame] = (meta, cells)
last_meta, last_cells = grids[max(grids)]
res = last_meta['resolution']
known = np.argwhere(last_cells > 0)
kx = (known[:, 1] + last_meta['x0'] + 0.5) * res
ky = (known[:, 0] + last_meta['y0'] + 0.5) * res
CX, CY = kx.mean(), ky.mean()
evals, evecs = np.linalg.eigh(np.cov(np.stack([kx - CX, ky - CY])))
ROT = -math.atan2(evecs[1, -1], evecs[0, -1])  # long axis to the panel's x


def rotate(x, y):
    c, s = math.cos(ROT), math.sin(ROT)
    x, y = np.asarray(x) - CX, np.asarray(y) - CY
    return c * x - s * y, s * x + c * y


rx_, ry_ = rotate(kx, ky)
X0, X1 = rx_.min() - args.margin, rx_.max() + args.margin
Y0, Y1 = ry_.min() - args.margin, ry_.max() + args.margin
TOP = 52  # room for the title
BOTTOM = 50
scale = min(PW / (X1 - X0), (PH - TOP - BOTTOM) / (Y1 - Y0))
OU = (PW - (X1 - X0) * scale) / 2
OV = TOP + (PH - TOP - BOTTOM - (Y1 - Y0) * scale) / 2


def px(x, y):
    x, y = rotate(x, y)
    return OU + (x - X0) * scale, OV + (Y1 - y) * scale


def frontiers(cells: np.ndarray) -> np.ndarray:
    free = cells == 1
    unknown = cells == 0
    near = np.zeros_like(unknown)
    near[1:, :] |= unknown[:-1, :]
    near[:-1, :] |= unknown[1:, :]
    near[:, 1:] |= unknown[:, :-1]
    near[:, :-1] |= unknown[:, 1:]
    return np.argwhere(free & near)


MAP_VOXEL = 0.04
map_keys: set = set()
map_pts: list = []


def add_to_map(st: dict) -> None:
    p = scan(st['frame'])
    keep = (p[:, 2] > -SENSOR_HEIGHT_M + 0.12) & (p[:, 2] < 1.3)  # not floor, not ceiling
    w = to_world(p[keep], pose_of(st))
    for k, q in zip(map(tuple, np.floor(w[:, :2] / MAP_VOXEL).astype(int)), w):
        if k not in map_keys:
            map_keys.add(k)
            map_pts.append(q[:2])


def map_view(st: dict, done: bool) -> Image.Image:
    panel = np.zeros((PH, PW, 3), np.uint8)
    panel[:] = (14, 15, 20)
    img = Image.fromarray(panel)
    draw = ImageDraw.Draw(img, 'RGBA')
    if st['grid'] in grids:
        meta, cells = grids[st['grid']]
        ys, xs = np.nonzero(cells)
        wx = (xs + meta['x0'] + 0.5) * res
        wy = (ys + meta['y0'] + 0.5) * res
        h = res / 2
        for x, y, value in zip(wx, wy, cells[ys, xs]):
            corners = [px(x + dx, y + dy) for dx, dy in ((-h, -h), (h, -h), (h, h), (-h, h))]
            draw.polygon(corners, fill=(58, 66, 84, 255) if value == 1 else (225, 228, 235, 255))
        for cy, cx in frontiers(cells):
            a, b = px((cx + meta['x0'] + 0.5) * res, (cy + meta['y0'] + 0.5) * res)
            draw.rectangle([a - 2, b - 2, a + 2, b + 2], fill=ORANGE + (255,))
    if map_pts:
        m = np.array(map_pts)
        a, b = px(m[:, 0], m[:, 1])
        for x, y in zip(a, b):
            draw.point((x, y), fill=CYAN + (90,))
    pose = pose_of(st)
    now = scan(st['frame'])
    now = now[(now[:, 2] > -SENSOR_HEIGHT_M + 0.12) & (now[:, 2] < 1.3)]
    w = to_world(now, pose)
    a, b = px(w[:, 0], w[:, 1])
    rx, ry = px(pose[0], pose[1])
    for x, y in zip(a[::6], b[::6]):
        draw.line([(rx, ry), (x, y)], fill=(80, 210, 235, 10))
    for x, y in zip(a, b):
        draw.rectangle([x - 1, y - 1, x, y], fill=(170, 245, 255, 255))
    if st['path'] and not done:
        draw.line([px(*p) for p in [pose[:2]] + st['path']], fill=YELLOW + (255,), width=2)
    if st['goal'] and not done:
        a, b = px(*st['goal'])
        draw.ellipse([a - 7, b - 7, a + 7, b + 7], outline=PINK + (255,), width=4)
    hx, hy = px(pose[0] + 0.45 * math.cos(pose[2]), pose[1] + 0.45 * math.sin(pose[2]))
    draw.line([(rx, ry), (hx, hy)], fill=WHITE + (255,), width=3)
    draw.ellipse([rx - 7, ry - 7, rx + 7, ry + 7], fill=RED + (255,), outline=WHITE + (255,),
                 width=2)
    state = ('DONE: nothing left to explore' if done else
             'driving to the next frontier' if st['status'] == 'goal' else
             'starting up' if st['status'] == 'init' else st['status'].replace('_', ' '))
    draw.text((10, 8), 'what the robot has mapped', font=FONT, fill=(240, 240, 240))
    draw.text((10, 30), f"{100 * st['coverage']:.0f} % of the {args.place}  |  "
              f"{len(map_pts)} map points", font=SMALL, fill=(200, 230, 240))
    draw.text((10, PH - 42), state, font=FONT, fill=(255, 200, 90) if not done else GREEN)
    draw.text((10, PH - 20), 'orange: frontier  pink: goal  cyan: LiDAR map', font=SMALL,
              fill=(180, 180, 180))
    return img


def quantize(image: Image.Image) -> Image.Image:
    n = 112 - len(KEY_COLOURS)
    cut = image.quantize(colors=n, method=Image.Quantize.MEDIANCUT)
    palette = cut.getpalette()[:3 * n] + [c for rgb in KEY_COLOURS for c in rgb]
    reference = Image.new('P', (1, 1))
    reference.putpalette(palette)
    return image.quantize(palette=reference, dither=Image.Dither.NONE)


frames = []
for n, st in enumerate(steps + [steps[-1]] * args.hold):
    done = n >= len(steps)
    if not done:
        add_to_map(st)
    i = min(n, len(steps) - 1)
    history = steps[max(0, i - args.accumulate + 1):i + 1]
    canvas = Image.new('RGB', (2 * PW, PH), (12, 13, 17))
    canvas.paste(lidar_view(st, history), (0, 0))
    canvas.paste(map_view(st, done), (PW, 0))
    ImageDraw.Draw(canvas).line([(PW, 0), (PW, PH)], fill=(40, 42, 50), width=2)
    frames.append(canvas)
    if n % 20 == 0:
        print('frame', n, flush=True)
gif = [quantize(f) for f in frames]
gif[0].save(args.out, save_all=True, append_images=gif[1:], duration=args.ms, loop=0,
            optimize=True)
frames[len(steps) * 3 // 5].save(args.out.with_suffix('.png'))
print('frames', len(frames), args.out.stat().st_size)
