#!/usr/bin/env python3
"""Render a closed-loop run in 3D: the simulated world, the robot and its Mid-360 scans.

Replays the run in the simulator (the same world file and the per-frame speed commands of
frames.csv; the simulator is deterministic for given commands, and the replayed truth is checked
against frames.csv: the commands are stored to 1 mm/s, so the replay drifts by centimetres) and
draws, from a camera that follows the robot: the world's boxes (floor and walls, flat-shaded),
the points the LiDAR has returned so far (the map it builds, dark), the current scan (orange),
the path driven (blue) and the robot. Every point is placed with the true pose at its own time;
points and path behind a wall, seen from the camera, are hidden.

  python3 render_run_3d.py RUN_DIR --out run3d.gif
"""

from __future__ import annotations

import argparse
import csv
import json
import math
from pathlib import Path
import sys

import numpy as np
from PIL import Image, ImageDraw, ImageFont

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from run_closed_loop import Env, FRAME_S, SENSOR_HEIGHT_M  # noqa: E402  (the harness)

WIDTH, HEIGHT = 800, 450
SKY = (246, 246, 246)
FLOOR = (228, 228, 228)
WALL_TOP = (205, 205, 205)
WALL_SIDES = ((168, 168, 168), (186, 186, 186))  # x-facing, y-facing
MAP_POINT = np.array([60, 60, 60], np.uint8)
SCAN = (244, 114, 48)  # categorical slot 2
PATH = (37, 125, 224)  # categorical slot 1
ROBOT = (25, 25, 25)
TEXT = (25, 25, 25)
TEXT_SECONDARY = (102, 102, 102)
VOXEL = 0.2  # [m] the accumulated map is kept one point per voxel
NEAR = 0.3  # [m] near clipping plane


def load_frames(path: Path) -> list[dict]:
    """Return frames.csv rows (speed commands, truth in the start frame, coverage)."""
    with open(path, encoding='utf-8') as f:
        return [{'v': float(r['v']), 'w': float(r['w']), 'tx': float(r['truth_x']),
                 'ty': float(r['truth_y']), 'coverage': float(r['coverage'])}
                for r in csv.DictReader(f)]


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
    """A pinhole camera behind and above the robot, looking ahead of it."""

    def __init__(self, robot: np.ndarray, yaw: float):
        forward = np.array([math.cos(yaw), math.sin(yaw), 0.0])
        self.eye = robot + np.array([0.0, 0.0, 9.0]) - 11.0 * forward
        target = robot + 7.0 * forward
        z = target - self.eye
        z /= np.linalg.norm(z)
        x = np.cross(z, [0.0, 0.0, 1.0])
        x /= np.linalg.norm(x)
        self.rot = np.stack([x, np.cross(z, x), z])
        self.f = 0.75 * WIDTH

    def to_camera(self, pts: np.ndarray) -> np.ndarray:
        """World points to camera coordinates (x right, y down, z forward)."""
        return (pts - self.eye) @ self.rot.T

    def pixels(self, cam: np.ndarray) -> np.ndarray:
        """Camera coordinates (z > 0) to pixels."""
        return np.stack([WIDTH / 2 + self.f * cam[:, 0] / cam[:, 2],
                         HEIGHT / 2 + self.f * cam[:, 1] / cam[:, 2]], axis=1)


def box_faces(box: dict) -> list[tuple[np.ndarray, np.ndarray, tuple]]:
    """Return the faces of a box as (4 corners, outward normal, colour); floor: top only."""
    (x0, y0, z0), (x1, y1, z1) = box['min'], box['max']
    top = (np.array([[x0, y0, z1], [x1, y0, z1], [x1, y1, z1], [x0, y1, z1]]),
           np.array([0.0, 0.0, 1.0]))
    if z1 <= 0.0:
        return [(top[0], top[1], FLOOR)]
    sides = [
        (np.array([[x0, y0, z0], [x0, y1, z0], [x0, y1, z1], [x0, y0, z1]]), [-1, 0, 0], 0),
        (np.array([[x1, y0, z0], [x1, y1, z0], [x1, y1, z1], [x1, y0, z1]]), [1, 0, 0], 0),
        (np.array([[x0, y0, z0], [x1, y0, z0], [x1, y0, z1], [x0, y0, z1]]), [0, -1, 0], 1),
        (np.array([[x0, y1, z0], [x1, y1, z0], [x1, y1, z1], [x0, y1, z1]]), [0, 1, 0], 1)]
    return [(top[0], top[1], WALL_TOP)] + [
        (c, np.array(n, float), WALL_SIDES[k]) for c, n, k in sides]


def clip_near(cam: np.ndarray) -> np.ndarray:
    """Clip a polygon (camera coordinates) to z >= NEAR (Sutherland-Hodgman)."""
    out = []
    for i in range(len(cam)):
        a, b = cam[i], cam[(i + 1) % len(cam)]
        if a[2] >= NEAR:
            out.append(a)
        if (a[2] >= NEAR) != (b[2] >= NEAR):
            t = (NEAR - a[2]) / (b[2] - a[2])
            out.append(a + t * (b - a))
    return np.array(out)


def visible(eye: np.ndarray, pts: np.ndarray, walls: np.ndarray) -> np.ndarray:
    """Return which points no wall box (shrunk by 5 cm) hides from eye."""
    keep = np.ones(len(pts), bool)
    d = pts - eye
    with np.errstate(divide='ignore', invalid='ignore'):
        inv = 1.0 / d
        for lo, hi in walls:
            t0 = (lo + 0.05 - eye) * inv
            t1 = (hi - 0.05 - eye) * inv
            tmin = np.nanmax(np.minimum(t0, t1), axis=1)
            tmax = np.nanmin(np.maximum(t0, t1), axis=1)
            keep &= ~((tmax >= np.maximum(tmin, 0.0)) & (tmin < 0.98))
    return keep


def robot_faces(x: float, y: float, yaw: float) -> list[tuple[np.ndarray, np.ndarray, tuple]]:
    """Return a 0.6 x 0.45 x 0.35 m box at the robot's pose (top and sides)."""
    c, s = math.cos(yaw), math.sin(yaw)
    corners = []
    for z in (0.0, 0.35):
        for dx, dy in ((-0.3, -0.225), (0.3, -0.225), (0.3, 0.225), (-0.3, 0.225)):
            corners.append([x + c * dx - s * dy, y + s * dx + c * dy, z])
    p = np.array(corners)
    faces = [(p[[4, 5, 6, 7]], np.array([0, 0, 1.0]))]
    for i in range(4):
        j = (i + 1) % 4
        mid = (p[i] + p[j]) / 2 - np.array([x, y, 0.0])
        faces.append((p[[i, j, j + 4, i + 4]], mid / np.linalg.norm(mid)))
    return [(f, n, ROBOT) for f, n in faces]


def draw_faces(draw: ImageDraw.ImageDraw, cam: Camera, faces) -> None:
    """Draw the faces turned to the camera, farthest first."""
    items = []
    for corners, normal, color in faces:
        if np.dot(normal, cam.eye - corners.mean(axis=0)) <= 0.0:
            continue  # back face
        cc = clip_near(cam.to_camera(corners))
        if len(cc) < 3:
            continue
        items.append((float(np.linalg.norm(corners.mean(axis=0) - cam.eye)), cc, color))
    for _, cc, color in sorted(items, key=lambda it: -it[0]):
        draw.polygon([tuple(p) for p in cam.pixels(cc)], fill=color)


def main(argv: list[str] | None = None) -> int:
    """Replay the run and write the GIF."""
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('run', type=Path)
    parser.add_argument('--out', type=Path, required=True)
    parser.add_argument('--every', type=int, default=30, help='render every N frames')
    parser.add_argument('--frame-ms', type=int, default=90)
    args = parser.parse_args(argv)

    frames = load_frames(args.run / 'frames.csv')
    world = json.loads((args.run / 'world.json').read_text(encoding='utf-8'))
    metrics = json.loads((args.run / 'metrics.json').read_text(encoding='utf-8'))
    start = world['start']
    c0, s0 = math.cos(start[2]), math.sin(start[2])
    faces = [f for b in world['boxes'] for f in box_faces(b)]
    walls = [(np.array(b['min'], float), np.array(b['max'], float)) for b in world['boxes']
             if b['max'][2] > 0.0]
    env = Env(args.run / 'world.json')
    try:
        font = ImageFont.load_default(size=17)
        small = ImageFont.load_default(size=14)
    except TypeError:  # Pillow < 10.1
        font = small = ImageFont.load_default()

    voxels: dict[tuple, np.ndarray] = {}
    path: list[list[float]] = []
    images = []
    prev = None
    worst = 0.0
    try:
        for k, row in enumerate(frames):
            header, points, _ = env.step(row['v'], row['w'])
            cur = tuple(header['truth'])
            dx, dy = cur[0] - start[0], cur[1] - start[1]
            worst = max(worst, math.hypot(c0 * dx + s0 * dy - row['tx'],
                                          -s0 * dx + c0 * dy - row['ty']))
            pts = world_points(points, prev or cur, cur)
            prev = cur
            path.append([cur[0], cur[1], 0.03])
            if k % 3 == 0 and len(pts):
                keys = np.floor(pts[::2] / VOXEL).astype(np.int64)
                for key, p in zip(map(tuple, keys), pts[::2]):
                    voxels.setdefault(key, p)
            if k % args.every:
                continue
            cam = Camera(np.array([cur[0], cur[1], SENSOR_HEIGHT_M]), cur[2])
            pil = Image.new('RGB', (WIDTH, HEIGHT), SKY)
            draw = ImageDraw.Draw(pil)
            draw_faces(draw, cam, faces)
            img = np.asarray(pil).copy()
            for cloud, color, size in ((np.array(list(voxels.values())), MAP_POINT, 1),
                                       (pts[::2], np.array(SCAN, np.uint8), 2)):
                if len(cloud) == 0:
                    continue
                cc = cam.to_camera(cloud)
                ok = (cc[:, 2] > NEAR) & visible(cam.eye, cloud, walls)
                uv = cam.pixels(cc[ok]).astype(int)
                for du in range(size):
                    for dv in range(size):
                        u, v = uv[:, 0] + du, uv[:, 1] + dv
                        inside = (u >= 0) & (u < WIDTH) & (v >= 0) & (v < HEIGHT)
                        img[v[inside], u[inside]] = color
            pil = Image.fromarray(img)
            draw = ImageDraw.Draw(pil)
            pp = np.array(path[::3] + [path[-1]])
            cc = cam.to_camera(pp)
            ok = (cc[:, 2] > NEAR) & visible(cam.eye, pp, walls)
            uv = cam.pixels(np.where(ok[:, None], cc, 1.0))
            for i in range(1, len(pp)):
                if ok[i] and ok[i - 1]:
                    draw.line([tuple(uv[i - 1]), tuple(uv[i])], fill=PATH, width=3)
            draw_faces(draw, cam, robot_faces(cur[0], cur[1], cur[2]))
            draw.text((14, 10), f't = {k * FRAME_S:4.0f} s   coverage '
                      f'{row["coverage"] * 100:4.1f} %', fill=TEXT, font=font)
            draw.text((14, HEIGHT - 24),
                      'ROS 2 closed loop: RKO-LIO + graph_based_slam + lidarslam_active'
                      f' ({metrics["world"]}, seed {metrics["seed"]})', fill=TEXT_SECONDARY,
                      font=small)
            lx = WIDTH - 210
            for j, (label, color) in enumerate((('current Mid-360 scan', SCAN),
                                                ('LiDAR map so far', tuple(MAP_POINT)),
                                                ('path', PATH))):
                draw.line([(lx, 18 + 20 * j), (lx + 22, 18 + 20 * j)], fill=color, width=4)
                draw.text((lx + 30, 10 + 20 * j), label, fill=TEXT, font=small)
            images.append(pil)
    finally:
        env.close()
    if worst > 0.5:
        raise SystemExit(f'the replay drove another path (up to {worst:.2f} m from the run)')
    images += [images[-1]] * 10
    args.out.parent.mkdir(parents=True, exist_ok=True)
    images[0].save(args.out, save_all=True, append_images=images[1:], duration=args.frame_ms,
                   loop=0, optimize=True)
    print(f'{args.out}: {len(images)} frames, replay within {worst:.3f} m of the run')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
