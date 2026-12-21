#!/usr/bin/env python3
"""Render a closed-loop run inside a Gaussian-splat scene: the photoreal view, scans, map.

For a run made in a world built from a 3DGS capture (run_closed_loop.py --world-file): replays
the run in the simulator (the speed commands of frames.csv), renders the splat scene with
``rne_splat_render`` from a chase camera behind the robot, and draws over each image the current
Mid-360 scan (hidden behind surfaces with the splat depth), the path, the robot, and a mini-map
of the LiDAR map built so far. With ``--robot`` (an RNE robot asset, e.g. RNE's LeKiwi), the
robot is rendered by RNE in the splat scene from its CAD meshes, with a mast and a Mid-360 at the
simulator's sensor height; otherwise it is drawn as two boxes. The simulator frame is z-up; the
splat scene is RNE's y-up frame (x, y, z) -> (x, z, -y).

  python3 render_splat_run.py RUN_DIR --manifest SCENE.rne.splat.toml --out run.gif \
      [--robot RNE/assets/robots/lekiwi.rne.robot.toml --robot-yaw-offset -1.5708]
"""

from __future__ import annotations

import argparse
import csv
import json
import math
from pathlib import Path
import subprocess
import sys

import numpy as np
from PIL import Image, ImageDraw, ImageFont

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from run_closed_loop import Env, FRAME_S, SENSOR_HEIGHT_M  # noqa: E402

RENDERER = HERE / 'target' / 'release' / 'rne_splat_render'
SCAN = (244, 114, 48)  # categorical slot 2
PATH = (37, 125, 224)  # categorical slot 1
ROBOT = (30, 30, 30)
TEXT = (25, 25, 25)
PANEL = (255, 255, 255)


def world_points(points: np.ndarray, prev: tuple, cur: tuple) -> np.ndarray:
    """Sensor-frame points to the world, each with the pose interpolated at its own time."""
    if len(points) == 0:
        return np.zeros((0, 3))
    t = points['timestamp'].astype(np.float64)
    a = (t - t.min()) / max(t.max() - t.min(), 1.0)
    x = prev[0] + (cur[0] - prev[0]) * a
    y = prev[1] + (cur[1] - prev[1]) * a
    yaw = prev[2] + math.atan2(math.sin(cur[2] - prev[2]), math.cos(cur[2] - prev[2])) * a
    c, s = np.cos(yaw), np.sin(yaw)
    px, py = points['x'].astype(np.float64), points['y'].astype(np.float64)
    return np.stack([x + c * px - s * py, y + s * px + c * py,
                     points['z'].astype(np.float64) + SENSOR_HEIGHT_M], axis=1)


class Camera:
    """Pinhole camera in the simulator frame (z-up), matching rne_splat_render's look-at."""

    def __init__(self, eye, target, width, height, fov_y_deg):
        self.eye, self.target = np.asarray(eye, float), np.asarray(target, float)
        self.fwd = (self.target - self.eye) / np.linalg.norm(self.target - self.eye)
        right = np.cross(self.fwd, [0.0, 0.0, 1.0])
        self.right = right / np.linalg.norm(right)
        self.up = np.cross(self.right, self.fwd)
        self.w, self.h = width, height
        self.f = (height / 2) / math.tan(math.radians(fov_y_deg) / 2)

    def project(self, pts):
        """Return pixel u, v and depth along the view axis."""
        d = pts - self.eye
        z = d @ self.fwd
        zs = np.where(z > 0.05, z, 0.05)
        u = self.w / 2 + self.f * (d @ self.right) / zs
        return u, self.h / 2 - self.f * (d @ self.up) / zs, z

    def rne_line(self, robot=None) -> str:
        """Return the pose line for rne_splat_render (RNE y-up), with the robot's base pose."""
        e, t = self.eye, self.target
        line = f'{e[0]} {e[2]} {-e[1]} {t[0]} {t[2]} {-t[1]}'
        if robot is not None:
            x, y, yaw = robot
            line += f' {x} 0.0 {-y} {yaw}'
        return line


def robot_faces(x, y, yaw):
    """Return the robot as box faces (body, then the LiDAR puck on top), z-up."""
    def box(cx, cy, hx, hy, z0, z1, color):
        c, s = math.cos(yaw), math.sin(yaw)
        pts = []
        for z in (z0, z1):
            for dx, dy in ((-hx, -hy), (hx, -hy), (hx, hy), (-hx, hy)):
                lx, ly = cx + dx, cy + dy
                pts.append([x + c * lx - s * ly, y + s * lx + c * ly, z])
        p = np.array(pts)
        faces = [(p[[i, (i + 1) % 4, (i + 1) % 4 + 4, i + 4]], color) for i in range(4)]
        return faces + [(p[[4, 5, 6, 7]], tuple(min(255, int(v * 1.35) + 20) for v in color))]
    return (box(0.0, 0.0, 0.3, 0.22, 0.05, 0.35, ROBOT)
            + box(0.1, 0.0, 0.07, 0.07, 0.35, SENSOR_HEIGHT_M + 0.04, SCAN))


def main(argv: list[str] | None = None) -> int:
    """Replay, render and composite the run."""
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('run', type=Path)
    parser.add_argument('--manifest', type=Path, required=True)
    parser.add_argument('--out', type=Path, required=True)
    parser.add_argument('--every', type=int, default=2, help='render every N frames (0.1 s)')
    parser.add_argument('--width', type=int, default=800)
    parser.add_argument('--height', type=int, default=450)
    parser.add_argument('--fov', type=float, default=70.0)
    parser.add_argument('--title', default='Autonomous exploration in a 3D Gaussian Splatting '
                        'house: lidarslam')
    parser.add_argument('--frame-ms', type=int, default=80)
    parser.add_argument('--robot', type=Path, help='RNE robot asset (*.rne.robot.toml) to render')
    parser.add_argument('--robot-yaw-offset', type=float, default=0.0,
                        help="rotation from the asset's front to +x [rad]")
    parser.add_argument('--rays', type=int, default=60, help='laser rays drawn per frame')
    args = parser.parse_args(argv)

    with open(args.run / 'frames.csv', encoding='utf-8') as f:
        rows = list(csv.DictReader(f))
    metrics = json.loads((args.run / 'metrics.json').read_text(encoding='utf-8'))
    env = Env(args.run / 'world.json')
    trace, scans, cams, coverage = [], [], [], []
    prev, smooth_yaw = None, None
    try:
        for k, row in enumerate(rows):
            header, points, _ = env.step(float(row['v']), float(row['w']))
            cur = tuple(header['truth'])
            pts = world_points(points, prev or cur, cur)
            prev = cur
            trace.append(cur)
            if smooth_yaw is None:
                smooth_yaw = cur[2]
            d = math.atan2(math.sin(cur[2] - smooth_yaw), math.cos(cur[2] - smooth_yaw))
            smooth_yaw += 0.06 * d
            scans.append(pts[::7])
            if k % args.every:
                continue
            fx, fy = math.cos(smooth_yaw), math.sin(smooth_yaw)
            eye = [cur[0] - 1.25 * fx, cur[1] - 1.25 * fy, 1.2]
            target = [cur[0] + 1.4 * fx, cur[1] + 1.4 * fy, 0.3]
            cams.append((k, Camera(eye, target, args.width, args.height, args.fov)))
            coverage.append(float(row['coverage']))
    finally:
        env.close()

    frames_dir = args.out.parent / (args.out.stem + '_splat')
    frames_dir.mkdir(parents=True, exist_ok=True)
    poses = frames_dir / 'poses.txt'
    poses.write_text('\n'.join(c.rne_line(trace[k] if args.robot else None) for k, c in cams)
                     + '\n', encoding='utf-8')
    robot = (['--robot', str(args.robot), '--robot-yaw-offset', str(args.robot_yaw_offset),
              '--sensor-height', str(SENSOR_HEIGHT_M)] if args.robot else [])
    subprocess.run([str(RENDERER), str(args.manifest), str(poses), str(frames_dir),
                    str(args.width), str(args.height), str(args.fov), *robot], check=True)
    rng = np.random.default_rng(0)

    try:
        font = ImageFont.load_default(size=19)
        small = ImageFont.load_default(size=14)
    except TypeError:  # Pillow < 10.1
        font = small = ImageFont.load_default()
    all_pts = np.concatenate([s for s in scans if len(s)])
    lo = all_pts[:, :2].min(axis=0) - 0.5
    hi = all_pts[:, :2].max(axis=0) + 0.5
    inset = 190
    scale = inset / max(hi - lo)
    seen: dict[tuple, bool] = {}
    images = []
    for i, (k, cam) in enumerate(cams):
        img = Image.open(frames_dir / f'{i:05d}.png').convert('RGB')
        depth = np.fromfile(frames_dir / f'{i:05d}.depth', '<f4').reshape(args.height, args.width)
        draw = ImageDraw.Draw(img, 'RGBA')
        # path on the floor
        path = np.array([[x, y, 0.02] for x, y, _ in trace[:k + 1:3]] + [[*trace[k][:2], 0.02]])
        u, v, z = cam.project(path)
        for j in range(1, len(path)):
            if z[j] > 0.2 and z[j - 1] > 0.2:
                draw.line([(u[j - 1], v[j - 1]), (u[j], v[j])], fill=PATH + (230,), width=4)
        # current scan, the last two frames, behind-surface points hidden
        recent = [s for s in scans[max(0, k - 1):k + 1] if len(s)]
        pts = np.concatenate(recent) if recent else np.zeros((0, 3))
        if len(pts):
            u, v, z = cam.project(pts)
            iu, iv = u.astype(int), v.astype(int)
            ok = (z > 0.2) & (iu >= 0) & (iu < args.width) & (iv >= 0) & (iv < args.height)
            ok[ok] &= z[ok] <= depth[iv[ok], iu[ok]] * 1.04 + 0.15
            # a few laser rays from the sensor to their returns in this scan
            x, y, _ = trace[k]
            su, sv, sz = cam.project(np.array([[x, y, SENSOR_HEIGHT_M]]))
            hits = np.flatnonzero(ok)
            hits = hits[hits >= len(pts) - len(scans[k])]  # this frame's returns
            if sz[0] > 0.2 and len(hits):
                for j in rng.choice(hits, min(args.rays, len(hits)), replace=False):
                    draw.line([(su[0], sv[0]), (u[j], v[j])], fill=SCAN + (55,), width=1)
            for a, b in zip(u[ok], v[ok]):
                draw.ellipse([a - 1.1, b - 1.1, a + 1.1, b + 1.1], fill=SCAN + (200,))
        # robot
        x, y, yaw = trace[k]
        if not args.robot:
            faces = []
            for corners, color in robot_faces(x, y, yaw):
                fu, fv, fz = cam.project(corners)
                if (fz > 0.1).all():
                    faces.append((float(fz.mean()), list(zip(fu, fv)), color))
            for _, poly, color in sorted(faces, key=lambda f: -f[0]):
                draw.polygon(poly, fill=color)
        # mini-map of the LiDAR map so far
        for s in scans[max(0, k - args.every + 1):k + 1]:
            for key in map(tuple, np.floor(s[(s[:, 2] > 0.2) & (s[:, 2] < 2.0), :2] / 0.08)
                           .astype(int)):
                seen[key] = True
        ox, oy = args.width - inset - 14, args.height - inset - 14
        draw.rounded_rectangle([ox - 6, oy - 6, ox + inset + 6, oy + inset + 6], 10,
                               fill=PANEL + (215,))
        if seen:
            cells = np.array(list(seen.keys())) * 0.08
            mu = ox + (cells[:, 0] - lo[0]) * scale
            mv = oy + inset - (cells[:, 1] - lo[1]) * scale
            for a, b in zip(mu, mv):
                draw.point((a, b), fill=(60, 60, 60, 255))
        tp = np.array([t[:2] for t in trace[:k + 1]])
        draw.line(list(zip(ox + (tp[:, 0] - lo[0]) * scale,
                           oy + inset - (tp[:, 1] - lo[1]) * scale)), fill=PATH + (255,), width=2)
        rx, ry = ox + (x - lo[0]) * scale, oy + inset - (y - lo[1]) * scale
        draw.ellipse([rx - 4, ry - 4, rx + 4, ry + 4], fill=SCAN + (255,))
        draw.text((ox, oy - 2), 'LiDAR scans so far', fill=TEXT, font=small)
        # captions
        draw.rounded_rectangle([10, 8, 10 + 560, 62], 8, fill=PANEL + (205,))
        draw.text((20, 12), args.title, fill=TEXT, font=font)
        draw.text((20, 38), f't = {k * FRAME_S:4.1f} s   explored {coverage[i] * 100:3.0f} %   '
                  f'orange: {"Mid-360 returns" if args.robot else "Mid-360 scan"}   blue: path',
                  fill=TEXT, font=small)
        images.append(img)
    end = images[-1].copy()
    ImageDraw.Draw(end, 'RGBA').text(
        (20, args.height - 28), f'exploration done: map error {metrics["final_map_ate_rmse_m"]} m',
        fill=(255, 255, 255), font=small)
    images += [end] * 15
    images[0].save(args.out, save_all=True, append_images=images[1:], duration=args.frame_ms,
                   loop=0, optimize=True)
    print(f'{args.out}: {len(images)} frames')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
