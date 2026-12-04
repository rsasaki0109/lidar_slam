#!/usr/bin/env python3
"""Render a first-person fly-through of a finished SLAM map (CPU only).

The map is rebuilt from the bag's scans at the estimated SLAM poses (as the
`slam` mode of render_lidar_demo.py does), then a camera walks along a stretch
of the same trajectory at eye height and looks ahead along the path.
Points are coloured by height and dimmed with distance.

Writes PNG frames frame_0000.png ... into --out-dir.
"""
import argparse
from pathlib import Path

import numpy as np
from PIL import Image

from render_lidar_demo import Camera, iter_scans, load_tum, pose_at, read_xyz, splat, turbo


def build_map(bag, topic, traj, leaf, stride, lidar_to_base):
    if lidar_to_base is not None:
        from render_lidar_demo import quat_to_rot
        t_lb = np.array(lidar_to_base[:3])
        r_lb = quat_to_rot(*lidar_to_base[3:])
    def merge(chunks):
        allp = np.concatenate(chunks)
        k = np.floor(allp / leaf).astype(np.int64)
        _, idx = np.unique(k, axis=0, return_index=True)  # first insertion wins
        return allp[np.sort(idx)]

    acc, pending = np.zeros((0, 3)), []
    for i, (stamp, msg) in enumerate(iter_scans(bag, topic)):
        if i % stride:
            continue
        pose = pose_at(traj, stamp)
        if pose is None:
            continue
        xyz = read_xyz(msg)
        xyz = xyz[np.linalg.norm(xyz, axis=1) < 40.0]
        if lidar_to_base is not None:
            xyz = xyz @ r_lb.T + t_lb
        world = xyz @ pose[1].T + pose[0]
        pending.append(world)
        if len(pending) >= 50:
            acc = merge([acc] + pending)
            pending = []
    return merge([acc] + pending)


def smooth(xyz, n):
    if n <= 1:
        return xyz
    kern = np.ones(n) / n
    pad = np.pad(xyz, ((n // 2, n - 1 - n // 2), (0, 0)), mode='edge')
    return np.stack([np.convolve(pad[:, d], kern, mode='valid') for d in range(3)], axis=1)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--bag', required=True)
    ap.add_argument('--topic', default='/livox/points')
    ap.add_argument('--estimate', required=True, help='TUM trajectory of the SLAM estimate')
    ap.add_argument('--out-dir', required=True)
    ap.add_argument('--start', type=float, required=True, help='seconds from the trajectory start')
    ap.add_argument('--end', type=float, required=True)
    ap.add_argument('--frames', type=int, default=120)
    ap.add_argument('--width', type=int, default=640)
    ap.add_argument('--height', type=int, default=360)
    ap.add_argument('--fov', type=float, default=80.0)
    ap.add_argument('--leaf', type=float, default=0.12)
    ap.add_argument('--scan-stride', type=int, default=2)
    ap.add_argument('--eye-up', type=float, default=0.4, help='camera height above the sensor path')
    ap.add_argument('--look-ahead', type=float, default=4.0, help='metres ahead along the path')
    ap.add_argument('--smooth-sec', type=float, default=2.0)
    ap.add_argument('--max-depth', type=float, default=45.0)
    ap.add_argument('--zcut', type=float, default=6.0, help='hide points this far above the path')
    ap.add_argument('--ground-below', type=float, default=1.2, help='ground depth below the sensor path')
    ap.add_argument('--color-span', type=float, default=8.0, help='metres of height across the colour map')
    ap.add_argument('--supersample', type=int, default=1, help='render this many times larger, then shrink')
    ap.add_argument('--near-dot', type=float, default=10.0, help='points nearer than this get 2 px dots')
    ap.add_argument('--map-cache', help='.npy cache for the rebuilt map')
    ap.add_argument('--lidar-to-base', type=float, nargs=7, metavar='V')
    args = ap.parse_args()

    traj = load_tum(args.estimate)
    if args.map_cache and Path(args.map_cache).exists():
        cloud = np.load(args.map_cache)
    else:
        cloud = build_map(args.bag, args.topic, traj, args.leaf, args.scan_stride, args.lidar_to_base)
        if args.map_cache:
            np.save(args.map_cache, cloud)
    print('map points', len(cloud))

    t0 = traj[0, 0]
    dt = np.median(np.diff(traj[:, 0]))
    pos = smooth(traj[:, 1:4], max(1, int(args.smooth_sec / dt)))
    seg = np.cumsum(np.r_[0.0, np.linalg.norm(np.diff(pos, axis=0), axis=1)])
    s_start = np.interp(t0 + args.start, traj[:, 0], seg)
    s_end = np.interp(t0 + args.end, traj[:, 0], seg)

    def at(s):
        return np.stack([np.interp(s, seg, pos[:, d]) for d in range(3)])

    out = Path(args.out_dir)
    out.mkdir(parents=True, exist_ok=True)
    ss = max(1, args.supersample)
    rw, rh = args.width * ss, args.height * ss
    cam = Camera(rw, rh, args.fov)
    bg = np.array([14, 17, 23], dtype=np.float64)
    for f in range(args.frames):
        # ease in and out so the loop does not jerk
        u = 0.5 - 0.5 * np.cos(np.pi * f / max(1, args.frames - 1))
        s = s_start + (s_end - s_start) * u
        here = at(s)
        eye = here + [0.0, 0.0, args.eye_up]
        target = at(min(s + args.look_ahead, seg[-1])) + [0.0, 0.0, args.eye_up - 0.3]
        if np.linalg.norm(target[:2] - eye[:2]) < 0.5:
            target = eye + [1.0, 0.0, -0.1]
        cam.look(eye, target)
        d = np.linalg.norm(cloud - eye, axis=1)
        keep = (d < args.max_depth) & (cloud[:, 2] < here[2] + args.zcut)
        pts, dist = cloud[keep], d[keep]
        # colour by height above the walker: ground blue, walls up through green to red
        rel = (pts[:, 2] - (here[2] - args.ground_below)) / args.color_span
        base = turbo(0.12 + 0.83 * np.clip(rel, 0.0, 1.0)).astype(np.float64)
        fog = np.clip(1.0 - dist / args.max_depth, 0.0, 1.0)[:, None] ** 0.5
        col = (base * fog + bg * (1 - fog)).astype(np.uint8)
        img = np.zeros((rh, rw, 3), dtype=np.uint8)
        img[:] = bg.astype(np.uint8)
        depth = np.full((rh, rw), np.inf)
        # bigger dots up close; nearest group last
        for lo, hi, size in ((args.near_dot, 1e9, 1), (0.0, args.near_dot, 2)):
            m = (dist >= lo) & (dist < hi)
            splat(img, depth, cam, pts[m], col[m], size=size)
        frame = Image.fromarray(img)
        if ss > 1:
            frame = frame.resize((args.width, args.height), Image.LANCZOS)
        frame.save(out / f'frame_{f:04d}.png')
        if f % 20 == 0:
            print('frame', f)


if __name__ == '__main__':
    main()
