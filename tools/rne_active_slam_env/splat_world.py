#!/usr/bin/env python3
"""Build a simulator world (z-up boxes) from a Gaussian-splat scene's walls and floor.

Reads an RNE splat manifest (``*.rne.splat.toml``: PLY, rotation, translation, floor at y = 0),
marks 0.1 m cells holding opaque splats at 0.25-2.0 m as walls and furniture and cells with
floor splats as floor, keeps the largest connected free area, and writes a world JSON for
run_closed_loop.py --world-file: a 2.6 m shell of boxes around the free space, the free area as
rectangles (coverage) and a start at the free cell farthest from obstacles. Splat units are taken
as metres.

  python3 splat_world.py SCENE.rne.splat.toml --out world.json
"""

from __future__ import annotations

import argparse
from collections import deque
import json
from pathlib import Path
import tomllib

import numpy as np

RES = 0.1


def load_splats(manifest: Path):
    """Return splat positions (RNE y-up, the manifest's pose applied) and their opacity."""
    spec = tomllib.loads(manifest.read_text(encoding='utf-8'))
    ply = manifest.parent / spec['ply_path']
    with open(ply, 'rb') as f:
        header = b''
        while True:
            line = f.readline()
            header += line
            if line.strip() == b'end_header':
                break
        props = [ln.split()[-1].decode() for ln in header.splitlines()
                 if ln.startswith(b'property')]
        n = int([ln for ln in header.splitlines()
                 if ln.startswith(b'element vertex')][0].split()[-1])
        d = np.frombuffer(f.read(n * 4 * len(props)), dtype='<f4').reshape(n, len(props))
    col = {p: i for i, p in enumerate(props)}
    x, y, z, w = spec.get('rotation_xyzw', [0.0, 0.0, 0.0, 1.0])
    rot = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                    [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                    [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])
    p = d[:, :3].astype(np.float64) @ rot.T * spec.get('scale', 1.0) \
        + np.array(spec.get('translation_m', [0.0, 0.0, 0.0]))
    return p, 1.0 / (1.0 + np.exp(-d[:, col['opacity']]))


def main() -> int:
    """Write the world JSON."""
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('manifest', type=Path)
    parser.add_argument('--out', type=Path, required=True)
    parser.add_argument('--box-lidar', action='store_true',
                        help='let the LiDAR hit the proxy boxes instead of the Gaussians')
    parser.add_argument('--floor-fill', type=int, default=3,
                        help='close floor holes up to this many 0.1 m cells (sparser floors: more)')
    parser.add_argument('--wall-min', type=int, default=3,
                        help='opaque splats at wall height in a 0.1 m cell to call it a wall')
    args = parser.parse_args()
    p, op = load_splats(args.manifest)
    # simulator frame (z-up): x = rne x, y = -rne z, z = rne y
    q = np.stack([p[:, 0], -p[:, 2], p[:, 1]], axis=1)
    x0, y0 = np.floor(q[:, 0].min()) - 1, np.floor(q[:, 1].min()) - 1
    W = int((q[:, 0].max() + 1 - x0) / RES) + 1
    H = int((q[:, 1].max() + 1 - y0) / RES) + 1

    def grid(mask):
        g = np.zeros((H, W), np.int32)
        ix = ((q[mask, 0] - x0) / RES).astype(int)
        iy = ((q[mask, 1] - y0) / RES).astype(int)
        np.add.at(g, (iy, ix), 1)
        return g

    def dilate(m, r):
        out = m.copy()
        for dy in range(-r, r + 1):
            for dx in range(-r, r + 1):
                if dx * dx + dy * dy <= r * r:
                    out |= np.roll(np.roll(m, dy, 0), dx, 1)
        return out

    def erode(m, r):
        return ~dilate(~m, r)

    wall = grid((op > 0.3) & (q[:, 2] > 0.25) & (q[:, 2] < 2.0)) >= args.wall_min
    floor = grid((op > 0.3) & (q[:, 2] > -0.3) & (q[:, 2] < 0.15)) >= 1
    floor = erode(dilate(floor, args.floor_fill), args.floor_fill)  # fill the speckle holes
    wall = wall  # (no thickening: keeps the doorways passable)
    free = floor & ~wall
    # keep the largest connected free component
    lab = np.zeros(free.shape, np.int32)
    best = (0, 0)
    for (sy, sx) in zip(*np.nonzero(free)):
        if lab[sy, sx]:
            continue
        k = lab.max() + 1
        dq = deque([(sy, sx)])
        lab[sy, sx] = k
        size = 0
        while dq:
            y, x = dq.popleft()
            size += 1
            for dy, dx in ((1, 0), (-1, 0), (0, 1), (0, -1)):
                yy, xx = y + dy, x + dx
                if 0 <= yy < H and 0 <= xx < W and free[yy, xx] and not lab[yy, xx]:
                    lab[yy, xx] = k
                    dq.append((yy, xx))
        if size > best[1]:
            best = (k, size)
    free = lab == best[0]
    # obstacles: every non-free cell within 0.4 m of free space (a shell, not the whole outside)
    obstacle = dilate(free, 4) & ~free

    def rects(mask):
        """Greedy rectangles covering mask (rows first, then grow down)."""
        m = mask.copy()
        out = []
        for y in range(H):
            x = 0
            while x < W:
                if not m[y, x]:
                    x += 1
                    continue
                x1 = x
                while x1 < W and m[y, x1]:
                    x1 += 1
                y1 = y + 1
                while y1 < H and m[y1, x:x1].all():
                    y1 += 1
                m[y:y1, x:x1] = False
                out.append((x, y, x1, y1))
                x = x1
        return out

    boxes = [{'min': [x0 - 1, y0 - 1, -0.1], 'max': [x0 + W * RES + 1, y0 + H * RES + 1, 0.0]}]
    for a, b, c, d in rects(obstacle):
        boxes.append({'min': [round(x0 + a * RES, 3), round(y0 + b * RES, 3), 0.0],
                      'max': [round(x0 + c * RES, 3), round(y0 + d * RES, 3), 2.6]})
    free_rects = [[round(x0 + a * RES, 3), round(y0 + b * RES, 3), round(x0 + c * RES, 3),
                   round(y0 + d * RES, 3)] for a, b, c, d in rects(free)]
    # start: the free cell farthest from obstacles
    dist = np.zeros(free.shape)
    cur = free.copy()
    r = 0
    while cur.any():
        r += 1
        dist[cur] = r
        cur = erode(cur, 1)
    sy, sx = np.unravel_index(np.argmax(dist), dist.shape)
    start = [round(x0 + (sx + 0.5) * RES, 3), round(y0 + (sy + 0.5) * RES, 3), 0.0]
    world = {'boxes': boxes, 'start': start, 'starts': [start], 'seed': 1,
             'free_region': {'free_rects': free_rects}, 'imu_noise_scale': 1.0}
    if not args.box_lidar:
        # the LiDAR hits the Gaussians themselves; the boxes only stop the robot
        spec = tomllib.loads(args.manifest.read_text(encoding='utf-8'))
        world['splat'] = {
            'ply': str((args.manifest.parent / spec['ply_path']).resolve()),
            'rotation_xyzw': spec.get('rotation_xyzw', [0.0, 0.0, 0.0, 1.0]),
            'translation_m': spec.get('translation_m', [0.0, 0.0, 0.0]),
            'scale': spec.get('scale', 1.0)}
    args.out.write_text(json.dumps(world, indent=0) + '\n', encoding='utf-8')
    print(f'{len(boxes)} boxes, free area {free.sum() * RES * RES:.1f} m2, start {start}, '
          f'clearance {dist.max() * RES:.1f} m')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
