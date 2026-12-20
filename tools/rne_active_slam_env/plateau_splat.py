#!/usr/bin/env python3
"""Turn a window of a PLATEAU city model into a Gaussian-splat scene for the simulator.

PLATEAU (MLIT Japan, https://www.mlit.go.jp/plateau/) gives LOD2 buildings with textures.
This samples the walls and roofs into flat Gaussians, one every ``--spacing`` metres, coloured
from the textures (or by surface kind without one). The ground becomes grey Gaussians, and a
hedge closes the window so that the LiDAR sees its edge. The output is a 3DGS PLY and an RNE
splat manifest (``*.rne.splat.toml``). ``splat_world.py`` builds the simulator world from them,
the simulated Mid-360 hits the Gaussians, and ``rne_splat_render`` draws the textured city.

Frames: the window's south-west corner is the origin, x east and y north (z up); the PLY is in
RNE's y-up frame, (x, y, z) -> (x, z, -y).

  python3 plateau_splat.py BLDG.gml --window X0 X1 Y0 Y1 --out DIR [--spacing 0.3]
"""

from __future__ import annotations

import argparse
import math
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw

from plateau import load_buildings, load_roads, mesh_origin

C0 = 0.28209479177387814  # SH degree-0 constant: colour = 0.5 + C0 * f_dc
KIND_COLOUR = {'RoofSurface': (96, 98, 104), 'WallSurface': (196, 192, 182),
               'LOD1': (186, 184, 178), 'OuterCeilingSurface': (170, 170, 170),
               'OuterFloorSurface': (150, 150, 150), 'ClosureSurface': (180, 180, 180),
               'GroundSurface': (120, 120, 120)}


def newell_normal(v: np.ndarray) -> np.ndarray:
    n = np.zeros(3)
    for a, b in zip(v, np.roll(v, -1, axis=0)):
        n += [(a[1] - b[1]) * (a[2] + b[2]), (a[2] - b[2]) * (a[0] + b[0]),
              (a[0] - b[0]) * (a[1] + b[1])]
    return n / (np.linalg.norm(n) + 1e-12)


def quat_to(z_axis: np.ndarray) -> np.ndarray:
    """(w, x, y, z) rotating +z onto z_axis."""
    z = np.array([0.0, 0.0, 1.0])
    c = float(np.dot(z, z_axis))
    if c < -0.999999:
        return np.array([0.0, 1.0, 0.0, 0.0])
    axis = np.cross(z, z_axis)
    q = np.array([1.0 + c, *axis])
    return q / np.linalg.norm(q)


class Textures:
    def __init__(self, base: Path):
        self.base, self.cache = base, {}

    def sample(self, image: str, uv: np.ndarray) -> np.ndarray:
        if image not in self.cache:
            self.cache[image] = np.asarray(Image.open(self.base / image).convert('RGB'))
        img = self.cache[image]
        h, w = img.shape[:2]
        u = np.clip((uv[:, 0] % 1.0) * (w - 1), 0, w - 1).astype(int)
        v = np.clip((1.0 - uv[:, 1] % 1.0) * (h - 1), 0, h - 1).astype(int)
        return img[v, u].astype(np.float64)


# Untextured (LOD1) buildings: a wall colour and a roof colour per building.
WALLS = [(222, 218, 206), (236, 232, 222), (205, 196, 178), (190, 190, 192), (214, 200, 182),
         (176, 160, 140), (226, 222, 214), (200, 206, 210)]
ROOFS = [(78, 80, 86), (96, 72, 62), (110, 112, 116), (64, 72, 86), (128, 104, 88)]


def sample_polygon(poly: dict, spacing: float, rng: np.random.Generator,
                   textures: Textures, palette: tuple | None = None
                   ) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Points, normals and colours on a (fan-triangulated) polygon."""
    v = poly['xyz'][:-1] if np.allclose(poly['xyz'][0], poly['xyz'][-1]) else poly['xyz']
    uv = poly['uv']
    if uv is not None and len(uv) >= len(v):
        uv = uv[:len(v)]
    else:
        uv = None
    if len(v) < 3:
        return np.zeros((0, 3)), np.zeros((0, 3)), np.zeros((0, 3))
    n = newell_normal(v)
    pts, cols = [], []
    for i in range(1, len(v) - 1):
        a, b, c = v[0], v[i], v[i + 1]
        area = 0.5 * np.linalg.norm(np.cross(b - a, c - a))
        k = rng.poisson(area / spacing ** 2) if area > 0 else 0
        if k == 0:
            continue
        r1, r2 = rng.random(k), rng.random(k)
        flip = r1 + r2 > 1
        r1[flip], r2[flip] = 1 - r1[flip], 1 - r2[flip]
        pts.append(a + r1[:, None] * (b - a) + r2[:, None] * (c - a))
        if uv is not None:
            tuv = uv[0] + r1[:, None] * (uv[i] - uv[0]) + r2[:, None] * (uv[i + 1] - uv[0])
            cols.append(textures.sample(poly['image'], tuv))
        else:
            base = np.array(KIND_COLOUR.get(poly['kind'], (180, 180, 180)), float)
            if palette is not None:
                base = np.array(palette[1] if abs(n[2]) > 0.7 else palette[0], float)
            cols.append(base * (0.92 + 0.08 * rng.random((k, 1))))
    if not pts:
        return np.zeros((0, 3)), np.zeros((0, 3)), np.zeros((0, 3))
    p = np.concatenate(pts)
    return p, np.tile(n, (len(p), 1)), np.concatenate(cols)


def write_ply(path: Path, xyz, normal, colour, scale, opacity) -> None:
    """A 3DGS PLY (degree-0 SH): position, normal, f_dc, opacity, log scale, rotation."""
    n = len(xyz)
    # RNE y-up: (x, y, z) -> (x, z, -y)
    pos = np.stack([xyz[:, 0], xyz[:, 2], -xyz[:, 1]], 1)
    nrm = np.stack([normal[:, 0], normal[:, 2], -normal[:, 1]], 1)
    rot = np.array([quat_to(v) for v in nrm])
    f_dc = (np.clip(colour, 0, 255) / 255.0 - 0.5) / C0
    op = np.log(opacity / (1 - opacity))
    props = ['x', 'y', 'z', 'nx', 'ny', 'nz', 'f_dc_0', 'f_dc_1', 'f_dc_2', 'opacity',
             'scale_0', 'scale_1', 'scale_2', 'rot_0', 'rot_1', 'rot_2', 'rot_3']
    data = np.concatenate([pos, nrm, f_dc, np.full((n, 1), op), np.log(scale), rot], 1)
    header = ('ply\nformat binary_little_endian 1.0\n' + f'element vertex {n}\n' +
              ''.join(f'property float {p}\n' for p in props) + 'end_header\n')
    with open(path, 'wb') as f:
        f.write(header.encode())
        f.write(data.astype('<f4').tobytes())


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('gml', type=Path)
    parser.add_argument('--window', type=float, nargs=4, required=True,
                        metavar=('X0', 'X1', 'Y0', 'Y1'),
                        help="metres east/north of the GML mesh's south-west corner")
    parser.add_argument('--out', type=Path, required=True)
    parser.add_argument('--spacing', type=float, default=0.3, help='building surfaces [m]')
    parser.add_argument('--ground-spacing', type=float, default=0.5)
    parser.add_argument('--hedge-height', type=float, default=1.3)
    parser.add_argument('--tran', type=Path, help='PLATEAU roads (udx/tran) for the ground')
    args = parser.parse_args()
    x0, x1, y0, y1 = args.window
    rng = np.random.default_rng(0)
    buildings = load_buildings(args.gml, *mesh_origin(args.gml))
    textures = Textures(args.gml.parent)
    P, N, C, S = [], [], [], []
    footprint = Image.new('L', (int((x1 - x0) * 4), int((y1 - y0) * 4)), 0)
    fd = ImageDraw.Draw(footprint)
    kept = 0
    for b in buildings:
        centre = np.concatenate([p['xyz'] for p in b['polygons']]).mean(0)
        if not (x0 <= centre[0] <= x1 and y0 <= centre[1] <= y1):
            continue
        kept += 1
        palette = (WALLS[rng.integers(len(WALLS))], ROOFS[rng.integers(len(ROOFS))])
        for poly in b['polygons']:
            poly = {**poly, 'xyz': poly['xyz'] - [x0, y0, 0.0]}
            if poly['kind'] in ('RoofSurface', 'GroundSurface', 'LOD1'):
                fd.polygon([(x * 4, footprint.height - y * 4) for x, y, _ in poly['xyz']],
                           fill=255)
            if poly['kind'] == 'GroundSurface':
                continue
            p, n, c = sample_polygon(poly, args.spacing, rng, textures, palette)
            P.append(p), N.append(n), C.append(c)
            S.append(np.tile([args.spacing * 0.75, args.spacing * 0.75, 0.02], (len(p), 1)))
    w, h = x1 - x0, y1 - y0
    # Ground: grey with some variation, not under the buildings.
    fp = np.asarray(footprint) > 0
    g = args.ground_spacing
    gx, gy = np.meshgrid(np.arange(g / 2, w, g), np.arange(g / 2, h, g))
    gx, gy = gx.ravel() + rng.uniform(-g / 4, g / 4, gx.size), gy.ravel() + rng.uniform(
        -g / 4, g / 4, gy.size)
    free = ~fp[np.clip((footprint.height - gy * 4).astype(int), 0, footprint.height - 1),
               np.clip((gx * 4).astype(int), 0, footprint.width - 1)]
    gx, gy = gx[free], gy[free]
    shade = 118 + 14 * rng.standard_normal(len(gx))
    ground = np.stack([shade, shade, shade * 1.03], 1)
    if args.tran:
        # Roads asphalt, the rest (yards, lots, verges) grass and gravel.
        roads = Image.new('L', footprint.size, 0)
        rd = ImageDraw.Draw(roads)
        for poly in load_roads(args.tran, *mesh_origin(args.gml)):
            rd.polygon([((x - x0) * 4, footprint.height - (y - y0) * 4) for x, y in poly],
                       fill=255)
        on_road = np.asarray(roads)[
            np.clip((footprint.height - gy * 4).astype(int), 0, footprint.height - 1),
            np.clip((gx * 4).astype(int), 0, footprint.width - 1)] > 0
        k = len(gx)
        asphalt = 74 + 8 * rng.standard_normal(k)
        grass = np.stack([78 + 18 * rng.random(k), 112 + 26 * rng.random(k),
                          58 + 14 * rng.random(k)], 1)
        gravel = np.stack([150 + 20 * rng.random(k)] * 3, 1) * [1.0, 0.97, 0.9]
        rest = np.where((rng.random(k) < 0.7)[:, None], grass, gravel)
        ground = np.where(on_road[:, None], np.stack([asphalt, asphalt, asphalt * 1.04], 1),
                          rest)
    P.append(np.stack([gx, gy, np.zeros_like(gx)], 1))
    N.append(np.tile([0.0, 0.0, 1.0], (len(gx), 1)))
    C.append(ground)
    S.append(np.tile([g * 0.75, g * 0.75, 0.02], (len(gx), 1)))
    # A hedge just inside the window, so the LiDAR sees where the scene ends.
    hp = []
    for (ax, ay, bx, by) in ((0.5, 0.5, w - 0.5, 0.5), (w - 0.5, 0.5, w - 0.5, h - 0.5),
                             (w - 0.5, h - 0.5, 0.5, h - 0.5), (0.5, h - 0.5, 0.5, 0.5)):
        length = math.hypot(bx - ax, by - ay)
        k = int(length * args.hedge_height / 0.04)
        t, z = rng.random(k), rng.random(k) * args.hedge_height
        hp.append(np.stack([ax + (bx - ax) * t + rng.normal(0, 0.15, k),
                            ay + (by - ay) * t + rng.normal(0, 0.15, k), z], 1))
    hp = np.concatenate(hp)
    green = np.stack([40 + 25 * rng.random(len(hp)), 90 + 50 * rng.random(len(hp)),
                      35 + 20 * rng.random(len(hp))], 1)
    P.append(hp), C.append(green)
    nrm = rng.normal(size=(len(hp), 3))
    N.append(nrm / np.linalg.norm(nrm, axis=1, keepdims=True))
    S.append(np.tile([0.12, 0.12, 0.05], (len(hp), 1)))
    xyz, normal, colour, scale = (np.concatenate(a) for a in (P, N, C, S))
    args.out.mkdir(parents=True, exist_ok=True)
    ply = args.out / 'plateau_city.ply'
    write_ply(ply, xyz, normal, colour, scale, 0.99)
    (args.out / 'plateau_city.rne.splat.toml').write_text(
        'kind = "rne_gaussian_splat_environment"\nschema_version = 1\n'
        f'environment_id = "plateau.{args.gml.stem}.window"\nply_path = "{ply.name}"\n'
        'standin = false\ntranslation_m = [0.0, 0.0, 0.0]\nrotation_y_rad = 0.0\nscale = 1.0\n'
        'renderer_identity = "rne.gaussian_splat.v1"\n'
        f'coordinate_note = "PLATEAU {args.gml.name}, window {args.window} m from the mesh '
        "corner; source: Project PLATEAU (MLIT), https://www.mlit.go.jp/plateau/\"\n")
    print(f'{kept} buildings, {len(xyz)} Gaussians -> {ply}')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
