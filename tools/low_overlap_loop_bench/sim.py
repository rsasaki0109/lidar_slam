"""Simulated drives whose only loop closure shares little of what the sensor sees.

A world is a set of upright boxes (walls, racks, furniture, buildings) and vertical cylinders
(columns, trunks) on a floor. A drive is a list of submaps: one deskewed scan each, its true pose
and the pose of an odometry that drifts. Everything follows from (family, seed).

Families
  crossing  start in one corridor, come back through the corridor that crosses it: the two views
            share the junction only
  backside  along one side of a row of racks, back along the other side: mostly opposite faces
  opposite  a sensor with a 70 deg field of view drives a street and returns the other way
  aisles    NEGATIVE: look-alike aisles side by side. The drive ends in the neighbour of the aisle
            it started in, behind closed racks: hardly anything is shared
  aisles_long  the same hall after a longer way round it, with more drift: the wrong aisle is
            within reach, and some places are really revisited
  retrace   CONTROL: the corridors of crossing, but the drive ends on its own first metres, the
            same way round. The views overlap well and any method should close it
"""

from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

FAMILIES = ('crossing', 'backside', 'opposite', 'aisles', 'aisles_long',
            'retrace')
SPACING = 1.5  # m between submaps, the default of graph_based_slam's odometry input


@dataclass
class World:
    boxes: list = field(default_factory=list)      # cx, cy, z0, z1, half length, half width, yaw
    cylinders: list = field(default_factory=list)  # cx, cy, radius, z1
    ceiling: float | None = None

    def box(self, x0, y0, x1, y1, z1, z0=0.0, yaw=0.0):
        self.boxes.append((0.5 * (x0 + x1), 0.5 * (y0 + y1), z0, z1,
                           0.5 * abs(x1 - x0), 0.5 * abs(y1 - y0), yaw))

    def cast(self, origin, rays, max_range):
        """The range of each ray (inf: no return)."""
        with np.errstate(divide='ignore', invalid='ignore'):
            best = np.where(rays[:, 2] < 0, -origin[2] / rays[:, 2], np.inf)
            if self.ceiling is not None:
                best = np.minimum(best, np.where(
                    rays[:, 2] > 0, (self.ceiling - origin[2]) / rays[:, 2], np.inf))
            for cx, cy, z0, z1, hx, hy, yaw in self.boxes:
                if np.hypot(cx - origin[0], cy - origin[1]) - np.hypot(hx, hy) > max_range:
                    continue
                c, s = np.cos(yaw), np.sin(yaw)
                ox = c * (origin[0] - cx) + s * (origin[1] - cy)
                oy = -s * (origin[0] - cx) + c * (origin[1] - cy)
                dx, dy = c * rays[:, 0] + s * rays[:, 1], -s * rays[:, 0] + c * rays[:, 1]
                ax, bx = (-hx - ox) / dx, (hx - ox) / dx
                ay, by = (-hy - oy) / dy, (hy - oy) / dy
                az, bz = (z0 - origin[2]) / rays[:, 2], (z1 - origin[2]) / rays[:, 2]
                near = np.maximum(np.maximum(np.minimum(ax, bx), np.minimum(ay, by)),
                                  np.minimum(az, bz))
                far = np.minimum(np.minimum(np.maximum(ax, bx), np.maximum(ay, by)),
                                 np.maximum(az, bz))
                best = np.where((near <= far) & (near > 0) & (near < best), near, best)
            for cx, cy, radius, z1 in self.cylinders:
                ox, oy = origin[0] - cx, origin[1] - cy
                if np.hypot(ox, oy) > max_range:
                    continue
                a = rays[:, 0] ** 2 + rays[:, 1] ** 2
                b = ox * rays[:, 0] + oy * rays[:, 1]
                d = b * b - a * (ox * ox + oy * oy - radius * radius)
                t = (-b - np.sqrt(d)) / a
                hit = (d > 0) & (t > 0) & (origin[2] + t * rays[:, 2] < z1) & (t < best)
                best = np.where(hit, t, best)
        return np.where(best <= max_range, best, np.inf)


@dataclass
class Sensor:
    azimuth_deg: float = 360.0
    elevation_deg: tuple = (-7.0, 52.0)  # Livox MID-360
    rays: int = 20000                    # one 10 Hz scan
    max_range: float = 40.0
    min_range: float = 0.5
    noise: float = 0.02
    height: float = 0.8

    def scan(self, world, pose, rng):
        az = np.deg2rad(rng.uniform(-0.5, 0.5, self.rays) * self.azimuth_deg)
        el = np.deg2rad(rng.uniform(*self.elevation_deg, self.rays))
        rays = np.stack([np.cos(el) * np.cos(az), np.cos(el) * np.sin(az), np.sin(el)], axis=1)
        ranges = world.cast(pose[:3, 3], rays @ pose[:3, :3].T, self.max_range)
        keep = np.isfinite(ranges) & (ranges > self.min_range)
        ranges = ranges[keep] + rng.normal(0.0, self.noise, keep.sum())
        return (rays[keep] * ranges[:, None]).astype(np.float32)


MID360 = Sensor()
NARROW = Sensor(azimuth_deg=70.0, elevation_deg=(-20.0, 30.0), max_range=50.0, height=1.5)


@dataclass
class Drive:
    family: str
    seed: int
    world: World
    route: np.ndarray
    truth: np.ndarray     # N x 4 x 4
    odometry: np.ndarray  # N x 4 x 4
    travel: np.ndarray    # N, along the odometry
    scans: list


def _walls(world, rng, x0, y0, x1, y1, height, doors=True, thickness=0.15):
    """A corridor wall along x or y with doors (recesses 0.25 m deep) at uneven spacing."""
    along_x = abs(x1 - x0) > abs(y1 - y0)
    start, end = (x0, x1) if along_x else (y0, y1)
    level = y0 if along_x else x0
    s = start
    while s < end - 0.01:
        plain = min(end - s, rng.uniform(1.8, 6.0) if doors else end - s)
        door = min(end - s - plain, rng.uniform(0.8, 1.4)) if doors else 0.0
        for a, b, shift in ((s, s + plain, 0.0), (s + plain, s + plain + door, 1.0)):
            if b - a < 0.02:
                continue
            offset = level + shift * 0.25 * rng.choice([-1, 1])
            if along_x:
                world.box(a, offset - thickness / 2, b, offset + thickness / 2, height)
            else:
                world.box(offset - thickness / 2, a, offset + thickness / 2, b, height)
        s += plain + door


def _clutter(world, rng, count, area, size=(0.3, 0.9), height=(0.5, 1.9), clear=None):
    x0, y0, x1, y1 = area
    for _ in range(count):
        x, y = rng.uniform(x0, x1), rng.uniform(y0, y1)
        if clear is not None and _distance(clear, np.array([x, y])) < 1.1 + size[1] / 2:
            continue
        a, b = rng.uniform(*size, 2) / 2
        world.box(x - a, y - b, x + a, y + b, rng.uniform(*height), yaw=rng.uniform(0, np.pi))


def _distance(route, p):
    a, b = route[:-1], route[1:]
    ab = b - a
    t = np.clip(((p - a) * ab).sum(1) / np.maximum((ab ** 2).sum(1), 1e-9), 0, 1)
    return np.linalg.norm(a + t[:, None] * ab - p, axis=1).min()


def _crossing(rng, retrace=False):
    """A block of corridors. The start corridor runs along y = 0, the last leg along x = 0."""
    w = World(ceiling=rng.uniform(2.6, 3.4))
    half, h = rng.uniform(1.0, 1.6), w.ceiling
    lx, ly = rng.uniform(22, 34), rng.uniform(18, 28)
    start, stop = rng.uniform(4.0, 7.0), rng.uniform(3.5, 6.0)
    ext = 9.0
    # Block between the corridors, and the outside walls with an opening at the crossing.
    _walls(w, rng, half, half, lx - half, half, h)
    _walls(w, rng, half, ly - half, lx - half, ly - half, h)
    _walls(w, rng, half, half, half, ly - half, h)
    _walls(w, rng, lx - half, half, lx - half, ly - half, h)
    _walls(w, rng, half, -half, lx + half, -half, h)
    _walls(w, rng, -ext, -half, -half, -half, h)
    _walls(w, rng, -ext, half, -half, half, h)
    _walls(w, rng, -half, -ext, -half, -half, h)
    _walls(w, rng, half, -ext, half, -half, h)
    _walls(w, rng, -half, half, -half, ly + half, h)
    _walls(w, rng, -half, ly + half, lx + half, ly + half, h)
    _walls(w, rng, lx + half, -half, lx + half, ly + half, h)
    w.box(-ext - .1, -half, -ext, half, h)
    w.box(-half, -ext - .1, half, -ext, h)
    route = np.array([[start, 0.0], [lx, 0.0], [lx, ly], [0.0, ly], [0.0, stop]])
    if retrace:
        route = np.vstack([route[:4], [[0.0, 0.0], [start + 6.0, 0.0]]])
    for leg in range(4):  # things standing along the corridor walls
        a, b = route[leg], route[leg + 1]
        d = (b - a) / np.linalg.norm(b - a)
        for s in np.arange(1.0, np.linalg.norm(b - a) - 1.0, rng.uniform(5, 8)):
            p = a + d * (s + rng.uniform(0, 3)) + np.array([-d[1], d[0]]) * (
                half - 0.25) * rng.choice([-1, 1])
            size = rng.uniform(0.15, 0.3, 2)
            w.box(*(p - size), *(p + size), rng.uniform(0.5, 1.9))
    return w, route, MID360


def _retrace(rng):
    return _crossing(rng, retrace=True)


def _backside(rng):
    """A hall with one row of closed racks; out along one side, back along the other."""
    length, depth = rng.uniform(26, 40), rng.uniform(1.0, 1.6)
    aisle = rng.uniform(2.2, 3.2)
    side = depth / 2 + aisle
    w = World(ceiling=rng.uniform(5.0, 7.0))
    x = 0.0
    while x < length:
        n = rng.uniform(2.0, 4.0)
        w.box(x, -depth / 2 + rng.uniform(0, .1), x + n, depth / 2 - rng.uniform(0, .1),
              rng.uniform(2.6, 3.8))
        x += n + (rng.uniform(0.3, 0.9) if rng.uniform() < 0.35 else 0.0)
    for sign in (-1, 1):  # what stands behind each aisle differs
        x = -8.0
        while x < length + 8:
            n = rng.uniform(1.5, 4.0)
            y = sign * (side + aisle * rng.uniform(0.75, 1.1))
            w.box(x, y, x + n, y + sign * 1.0, rng.uniform(1.2, 4.0))
            x += n + rng.uniform(0.0, 1.5)
    for x in (-9.0, length + 9.0):
        w.box(x - .1, -side - 6, x + .1, side + 6, w.ceiling)
    for y in (-side - 6, side + 6):
        w.box(-9, y - .1, length + 9, y + .1, w.ceiling)
    begin, stop = rng.uniform(3, 8), rng.uniform(3, 8)
    turn = length + rng.uniform(2.5, 4.5)
    route = np.array([[begin, -side], [turn, -side], [turn, side], [stop, side]])
    return w, route, MID360


def _opposite(rng):
    """A street of buildings, trunks and parked cars, seen forward one way and then the other."""
    w = World()
    length, half = rng.uniform(70, 100), rng.uniform(6.0, 9.0)
    for sign in (-1, 1):
        x = -30.0
        while x < length + 40:
            n = rng.uniform(7, 16)
            y = sign * (half + rng.uniform(0.5, 4.0))
            w.box(x, y, x + n, y + sign * rng.uniform(6, 10), rng.uniform(4, 12))
            x += n + rng.uniform(1.0, 6.0)
        for x in np.arange(-25, length + 35, rng.uniform(8, 13)):
            w.cylinders.append((x + rng.uniform(-2, 2), sign * (half - rng.uniform(0, 1.0)),
                                rng.uniform(0.1, 0.25), rng.uniform(4, 7)))
        for x in np.arange(-20, length + 30, 9.0):
            if rng.uniform() < 0.5:
                a = x + rng.uniform(-2, 2)
                y = sign * (half - 2.2)
                w.box(a, y - 0.9, a + rng.uniform(3.8, 4.8), y + 0.9, rng.uniform(1.4, 1.9))
    for x in (-32.0, length + 42.0):
        w.box(x - 4, -14, x + 4, 14, 9)
    lane = 1.6
    begin, stop = rng.uniform(0, 8), rng.uniform(0, 8)
    route = np.array([[begin, -lane], [length, -lane], [length + 4, 0.0], [length, lane],
                      [stop, lane]])
    return w, route, NARROW


def _aisles(rng, long=False):
    """Equal racks in equal aisles: down one aisle, back up the next one."""
    length, depth, pitch = rng.uniform(24, 34), 1.1, rng.uniform(3.4, 4.2)
    w = World(ceiling=6.0)
    bay = rng.uniform(2.4, 3.0)
    n = int(length // bay)
    for row in range(-2, 4):
        y = row * pitch
        for i in range(n):
            w.box(i * bay, y - depth / 2, (i + 1) * bay - 0.12, y + depth / 2, 3.6)
    for x in (-6.0, n * bay + 6.0):
        w.box(x - .1, -3 * pitch, x + .1, 4 * pitch, 6.0)
    for y in (-3 * pitch, 4 * pitch):
        w.box(-6, y - .1, n * bay + 6, y + .1, 6.0)
    begin, stop = rng.uniform(5, 9), rng.uniform(5, 9)
    turn = n * bay + 3.0
    route = np.array([[begin, 0.5 * pitch], [turn, 0.5 * pitch], [turn, 1.5 * pitch],
                      [stop, 1.5 * pitch]])
    if long:
        route = np.array([[begin, 0.5 * pitch], [turn, 0.5 * pitch], [turn, -1.5 * pitch],
                          [-3.0, -1.5 * pitch], [-3.0, 2.5 * pitch], [turn, 2.5 * pitch],
                          [turn, 1.5 * pitch], [stop, 1.5 * pitch]])
    return w, route, MID360


def _aisles_long(rng):
    return _aisles(rng, long=True)


_BUILD = {'crossing': _crossing, 'backside': _backside, 'opposite': _opposite,
          'aisles': _aisles, 'aisles_long': _aisles_long, 'retrace': _retrace}


def _pose(x, y, z, yaw):
    c, s = np.cos(yaw), np.sin(yaw)
    pose = np.eye(4)
    pose[:2, :2] = [[c, -s], [s, c]]
    pose[:3, 3] = x, y, z
    return pose


def _drive_poses(route, height):
    """A pose every SPACING m along the route with rounded corners, heading along it."""
    dense = [route[0]]
    for i in range(1, len(route)):
        a, b = route[i - 1], route[i]
        n = max(2, int(np.linalg.norm(b - a) / 0.05))
        dense.extend(a + (b - a) * t for t in np.linspace(0, 1, n + 1)[1:])
    dense = np.asarray(dense)
    kernel = np.ones(41) / 41
    padded = np.pad(dense, ((20, 20), (0, 0)), mode='edge')
    smooth = np.stack([np.convolve(padded[:, k], kernel, 'valid') for k in range(2)], axis=1)
    step = np.r_[0, np.cumsum(np.linalg.norm(np.diff(smooth, axis=0), axis=1))]
    at = np.arange(0, step[-1], SPACING * 1.001)
    xy = np.stack([np.interp(at, step, smooth[:, k]) for k in range(2)], axis=1)
    ahead = np.stack([np.interp(at + 0.3, step, smooth[:, k]) for k in range(2)], axis=1)
    behind = np.stack([np.interp(at - 0.3, step, smooth[:, k]) for k in range(2)], axis=1)
    heading = np.arctan2(*(ahead - behind).T[::-1])
    return np.stack([_pose(x, y, height, yaw) for (x, y), yaw in zip(xy, heading)])


def drift(truth, rng, scale=0.01, yaw_deg_per_m=0.03, z_per_m=0.003):
    """Odometry: a constant scale and heading-rate error per drive, plus noise per step.

    ``scale``, ``yaw_deg_per_m`` and ``z_per_m`` are the standard deviations over drives.
    """
    s, w, z = rng.normal(0, scale), np.deg2rad(rng.normal(0, yaw_deg_per_m)), rng.normal(0, z_per_m)
    out = [truth[0]]
    for a, b in zip(truth[:-1], truth[1:]):
        step = np.linalg.inv(a) @ b
        length = np.linalg.norm(step[:3, 3])
        turn = w * length + np.deg2rad(rng.normal(0, 0.05))
        noise = _pose(0, 0, 0, turn)
        step = step @ noise
        step[:3, 3] = step[:3, 3] * (1 + s) + rng.normal(0, 0.005, 3) + [0, 0, z * length]
        out.append(out[-1] @ step)
    return np.stack(out)


def make_drive(family, seed, drift_scale=1.0):
    rng = np.random.default_rng([FAMILIES.index(family), seed])
    world, route, sensor = _BUILD[family](rng)
    truth = _drive_poses(route, sensor.height)
    odometry = drift(truth, np.random.default_rng([7, FAMILIES.index(family), seed]),
                     0.01 * drift_scale, 0.03 * drift_scale, 0.003 * drift_scale)
    scans = [sensor.scan(world, pose, rng) for pose in truth]
    travel = np.r_[0, np.cumsum(np.linalg.norm(np.diff(odometry[:, :3, 3], axis=0), axis=1))]
    return Drive(family, seed, world, route, truth, odometry, travel, scans)


def merged(scans, poses, indices):
    """The scans of ``indices`` in the frame ``poses`` are given in."""
    return np.concatenate([scans[i] @ poses[i][:3, :3].T + poses[i][:3, 3] for i in indices])


def voxel_down(points, size):
    keys = np.floor(points / size).astype(np.int64)
    _, inverse, counts = np.unique(keys, axis=0, return_inverse=True, return_counts=True)
    inverse = inverse.reshape(-1)
    return np.stack([np.bincount(inverse, points[:, k]) / counts for k in range(3)], axis=1)


def true_overlap(drive, target, source, radius=0.3, voxel=0.2):
    """The share of the source points with a target point within ``radius`` at the true poses."""
    from scipy.spatial import cKDTree
    a = voxel_down(merged(drive.scans, drive.truth, target), voxel)
    b = voxel_down(merged(drive.scans, drive.truth, source), voxel)
    distance, _ = cKDTree(a).query(b, distance_upper_bound=radius)
    return float(np.isfinite(distance).mean())
