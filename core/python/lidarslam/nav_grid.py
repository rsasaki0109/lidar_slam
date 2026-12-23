"""The occupancy grid of a long-term store, for a navigation stack (Nav2's static layer).

Every stored point is judged by its height above the nearest point of the robot's own path, which
follows ramps without a ground model. A cell with points in the obstacle band is occupied, one
with only ground is free, the rest is unknown. Unknown cells between free ones closer than
``gap`` (a scan's rings leave them on the floor) are free too. Where the robot has driven is free unless
something stands there. Points a later session removed (change evidence, edits) do not count.

  python -m lidarslam.nav_grid STORE --out DIR      # map.yaml and map.pgm for Nav2's map_server
"""

from __future__ import annotations

import argparse
from pathlib import Path

import numpy as np

FREE, OCCUPIED, UNKNOWN = 0, 100, -1
_PGM = {FREE: 254, OCCUPIED: 0, UNKNOWN: 205}  # map_server's trinary values


def densify(path: np.ndarray, step: float) -> np.ndarray:
    """``path`` (N x 3) with points at most ``step`` apart."""
    parts = [path[:1]]
    for a, b in zip(path[:-1], path[1:]):
        count = max(1, int(np.ceil(np.linalg.norm(b - a) / step)))
        parts.append(a + (b - a) * (np.arange(1, count + 1) / count)[:, None])
    return np.concatenate(parts)


class GridBuilder:
    """:func:`build` for points that arrive in pieces: holds counts per cell, not the points."""

    def __init__(self, paths: list[np.ndarray], resolution: float = 0.1,
                 ground_max_z: float = -0.4, obstacle_min_z: float = -0.3,
                 obstacle_max_z: float = 1.0, min_points: int = 2, max_range: float = 20.0,
                 robot_radius: float = 0.25, gap: float = 0.8):
        from scipy.spatial import cKDTree
        if resolution <= 0:
            raise ValueError('resolution must be positive')
        if not paths or not all(len(path) for path in paths):
            raise ValueError('a grid needs the path of every session')
        self.path = np.concatenate([densify(np.asarray(p, dtype=float), resolution)
                                    for p in paths])
        self.resolution, self.max_range, self.min_points = resolution, max_range, min_points
        self.ground_max_z = ground_max_z
        self.band = (obstacle_min_z, obstacle_max_z)
        self.robot_radius, self.gap = robot_radius, gap
        self._tree = cKDTree(self.path[:, :2])
        # Cells with points: their y and x index as one integer, the height of the path nearest to
        # their centre (nan beyond max_range), points at ground height and in the obstacle band.
        self._cells = np.zeros(0, dtype=np.int64)
        self._floor = np.zeros(0)
        self._ground = np.zeros(0, dtype=np.int64)
        self._band = np.zeros(0, dtype=np.int64)

    def _cell(self, xy: np.ndarray) -> np.ndarray:
        return np.floor(xy / self.resolution).astype(np.int64)

    def add(self, points: np.ndarray) -> None:
        """Adds points (N x 3, store frame)."""
        points = np.asarray(points, dtype=float).reshape(-1, 3)
        cell = self._cell(points[:, :2])
        cells, at = np.unique((cell[:, 1] << 32) + cell[:, 0] + (1 << 31), return_inverse=True)
        at = at.ravel()
        new = cells[~np.isin(cells, self._cells)]
        if len(new):
            known, size = self._cells, len(self._cells) + len(new)
            self._cells = np.union1d(known, new)
            kept, added = np.searchsorted(self._cells, known), np.searchsorted(self._cells, new)
            for name, values in (('_floor', self._path_height(new)), ('_ground', 0), ('_band', 0)):
                old = getattr(self, name)
                merged = np.zeros(size, dtype=old.dtype)
                merged[kept], merged[added] = old, values
                setattr(self, name, merged)
        where = np.searchsorted(self._cells, cells)
        height = points[:, 2] - self._floor[where][at]  # nan: too far from the path
        ground = height <= self.ground_max_z
        band = (height > self.band[0]) & (height <= self.band[1])
        self._ground[where] += np.bincount(at[ground], minlength=len(cells))
        self._band[where] += np.bincount(at[band], minlength=len(cells))

    def _indices(self, cells: np.ndarray) -> np.ndarray:
        """The (x, y) indices of ``cells``."""
        return np.stack([(cells & 0xffffffff) - (1 << 31), cells >> 32], axis=1)

    def _path_height(self, cells: np.ndarray) -> np.ndarray:
        centre = (self._indices(cells) + 0.5) * self.resolution
        distance, nearest = self._tree.query(centre, distance_upper_bound=self.max_range)
        height = np.full(len(cells), np.nan)
        near = np.isfinite(distance)
        height[near] = self.path[nearest[near], 2]
        return height

    def grid(self) -> tuple[np.ndarray, tuple[float, float]]:
        """The grid of the points so far (see :func:`build`)."""
        from scipy.ndimage import binary_closing
        path, resolution, radius = self.path[:, :2], self.resolution, self.robot_radius
        cells = self._indices(self._cells[np.isfinite(self._floor)])
        extent = np.concatenate([cells, self._cell(path - radius),
                                 self._cell(path + radius)])
        low = extent.min(axis=0)
        width, rows = extent.max(axis=0) - low + 1
        grid = np.full((int(rows), int(width)), UNKNOWN, dtype=np.int8)
        ground, occupied = (
            tuple((self._indices(self._cells[mask]) - low)[:, ::-1].T)
            for mask in (self._ground > 0, self._band >= self.min_points))
        grid[ground] = FREE
        reach = int(np.ceil(radius / resolution))
        for dx in range(-reach, reach + 1):
            for dy in range(-reach, reach + 1):
                if np.hypot(dx, dy) * resolution <= radius:
                    x, y = (self._cell(path + np.array([dx, dy]) * resolution) - low).T
                    grid[y, x] = FREE
        half = int(self.gap / 2 / resolution)
        if half > 0:
            y, x = np.ogrid[-half:half + 1, -half:half + 1]
            padded = np.pad(grid == FREE, half)
            grid[binary_closing(padded, x * x + y * y <= half * half)[half:-half,
                                                                      half:-half]] = FREE
        grid[occupied] = OCCUPIED
        return grid, (float(low[0] * resolution), float(low[1] * resolution))


def build(points: np.ndarray, paths: list[np.ndarray],
          **options) -> tuple[np.ndarray, tuple[float, float]]:
    """The grid (rows along y, int8 as nav_msgs/OccupancyGrid) and its lower left corner.

    ``points`` (N x 3) and ``paths`` (each M x 3) are in the store frame. ``options`` are those
    of :class:`GridBuilder`. Heights are relative to the nearest path point, so to the base frame
    the odometry tracks. Points farther than ``max_range`` from every path are left out.
    ``robot_radius`` is the half width around the paths that is free unless occupied. ``gap`` [m]
    is the widest unknown gap filled.
    """
    builder = GridBuilder(paths, **options)
    builder.add(points)
    return builder.grid()


def from_store(store, **options) -> tuple[np.ndarray, tuple[float, float]]:
    """:func:`build` on the committed sessions of a :class:`lidarslam.store.Store`."""
    from lidarslam.height_check import submap_positions
    directories, transforms = zip(*store._aligned_sessions())
    builder = GridBuilder(submap_positions(directories, transforms), **options)
    store.visit_points(lambda chunk: builder.add(
        chunk['xyz'][(chunk['state'] == 0) | (chunk['state'] == 3)]))
    return builder.grid()


def write(grid: np.ndarray, origin: tuple[float, float], resolution: float,
          directory: str | Path) -> Path:
    """Writes ``map.pgm`` and ``map.yaml`` (Nav2's map_server format); returns the YAML path."""
    directory = Path(directory)
    directory.mkdir(parents=True, exist_ok=True)
    image = np.full(grid.shape, _PGM[UNKNOWN], dtype=np.uint8)
    image[grid == FREE] = _PGM[FREE]
    image[grid == OCCUPIED] = _PGM[OCCUPIED]
    with (directory / 'map.pgm').open('wb') as handle:
        handle.write(f'P5\n{grid.shape[1]} {grid.shape[0]}\n255\n'.encode())
        handle.write(image[::-1].tobytes())  # the image's first row is the grid's last
    path = directory / 'map.yaml'
    path.write_text(f'image: map.pgm\nmode: trinary\nresolution: {resolution:g}\n'
                    f'origin: [{origin[0]:.6f}, {origin[1]:.6f}, 0.0]\nnegate: 0\n'
                    'occupied_thresh: 0.65\nfree_thresh: 0.196\n', encoding='utf-8')
    return path


def read(path: str | Path) -> tuple[np.ndarray, tuple[float, float], float]:
    """Reads what :func:`write` wrote: the grid, its lower left corner and its resolution."""
    import yaml
    path = Path(path)
    info = yaml.safe_load(path.read_text(encoding='utf-8'))
    data = (path.parent / info['image']).read_bytes()
    magic, size, _, pixels = data.split(b'\n', 3)
    if magic != b'P5':
        raise ValueError(f'{path}: not a grid written by lidarslam.nav_grid')
    width, height = map(int, size.split())
    image = np.frombuffer(pixels, dtype=np.uint8).reshape(height, width)[::-1]
    grid = np.full(image.shape, UNKNOWN, dtype=np.int8)
    grid[image == _PGM[FREE]] = FREE
    grid[image == _PGM[OCCUPIED]] = OCCUPIED
    return grid, (float(info['origin'][0]), float(info['origin'][1])), float(info['resolution'])


def main(argv: list[str] | None = None) -> int:
    from lidarslam.store import Store
    parser = argparse.ArgumentParser(prog='python -m lidarslam.nav_grid',
                                     description=__doc__.split('\n')[0])
    parser.add_argument('store', type=Path)
    parser.add_argument('--out', type=Path, required=True, help='directory for map.yaml, map.pgm')
    parser.add_argument('--resolution', type=float, default=0.1)
    parser.add_argument('--ground-max-z', type=float, default=-0.4,
                        help='highest ground point, relative to the base frame')
    parser.add_argument('--obstacle-min-z', type=float, default=-0.3)
    parser.add_argument('--obstacle-max-z', type=float, default=1.0)
    parser.add_argument('--max-range', type=float, default=20.0)
    parser.add_argument('--robot-radius', type=float, default=0.25)
    parser.add_argument('--gap', type=float, default=0.8,
                        help='fill unknown gaps between free cells up to this wide [m]')
    args = parser.parse_args(argv)
    grid, origin = from_store(
        Store.open(args.store), resolution=args.resolution, ground_max_z=args.ground_max_z,
        obstacle_min_z=args.obstacle_min_z, obstacle_max_z=args.obstacle_max_z,
        max_range=args.max_range, robot_radius=args.robot_radius, gap=args.gap)
    path = write(grid, origin, args.resolution, args.out)
    print(f'{path}: {grid.shape[1]} x {grid.shape[0]} cells, {int((grid == OCCUPIED).sum())} '
          f'occupied, {int((grid == FREE).sum())} free')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
