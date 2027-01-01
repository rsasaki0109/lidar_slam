"""Extension: propose loops between submaps that look alike, where the odometry's drift allows it.

    python -m lidarslam map <log> ... --extension examples/extensions/look_alike_loops.py

Two submaps are compared by what was seen: the highest point in each cell of a polar grid around them (Scan
Context, Kim and Kim, IROS 2018), at every heading. The most similar pairs are proposed, and the backend
registers their scans and leaves out what does not fit.

That two scans fit does not prove that they show one place: corridors, rooms and aisles repeat. So a pair is
proposed only if the odometry, with max_drift of the way between, may have been there. The next one of equal
aisles can still be near enough: not for warehouses, and always look at the result (docs/extensions.md has the
numbers).

Parameters (--extension-param LookAlikeLoops.NAME:=VALUE):
  max_range        [m] of the grid (default 40)
  max_distance     proposed below this descriptor distance, 0 (equal) to 1 (default 0.35)
  max_loops        at most this many proposals (default 20)
  max_drift        of the odometry, as a part of the way between the two passes (default 0.02)
  min_travel       [m] walked between the two passes (default 30)
  search_radius_m  how far the registration may move the second scan (default 5)
"""

import numpy as np

from lidarslam.extension import Extension, Loop

RINGS, SECTORS = 20, 60
SAME_PLACE_M = 2.0  # two scans of one place are taken up to this far apart
APART = 8  # submaps: a pair this near to a better or a found one adds nothing


def rotation(pose):
    x, y, z, w = pose[3:]
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def about_z(angle):
    c, s = np.cos(angle), np.sin(angle)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def quaternion(r):
    """[x, y, z, w] of a rotation matrix: the eigenvector of its largest eigenvalue."""
    k = np.array([[r[0, 0] - r[1, 1] - r[2, 2], 0, 0, 0],
                  [r[0, 1] + r[1, 0], r[1, 1] - r[0, 0] - r[2, 2], 0, 0],
                  [r[0, 2] + r[2, 0], r[1, 2] + r[2, 1], r[2, 2] - r[0, 0] - r[1, 1], 0],
                  [r[2, 1] - r[1, 2], r[0, 2] - r[2, 0], r[1, 0] - r[0, 1], np.trace(r)]])
    return np.linalg.eigh(k)[1][:, -1]


def describe(points, max_range):
    """The highest point per ring and sector above the lowest one, as unit columns (0: seen nothing)."""
    distance = np.hypot(points[:, 0], points[:, 1])
    near = (distance > 0.5) & (distance < max_range)
    points, distance = points[near], distance[near]
    grid = np.zeros((RINGS, SECTORS))
    if len(points) == 0:
        return grid
    ring = (distance / max_range * RINGS).astype(int)
    sector = ((np.arctan2(points[:, 1], points[:, 0]) / (2 * np.pi)) % 1.0 * SECTORS).astype(int) % SECTORS
    np.maximum.at(grid, (ring, sector), points[:, 2] - np.percentile(points[:, 2], 1) + 0.1)
    length = np.linalg.norm(grid, axis=0)
    return grid / np.where(length > 0, length, 1.0)


class LookAlikeLoops(Extension):
    def __init__(self, max_range=40.0, max_distance=0.35, max_loops=20, max_drift=0.02, min_travel=30.0,
                 search_radius_m=5.0):
        self.max_range, self.max_distance, self.max_loops = max_range, max_distance, max_loops
        self.max_drift, self.min_travel, self.search_radius_m = max_drift, min_travel, search_radius_m
        self.proposed = []

    def propose_loops(self, submaps, loops, points):
        if len(submaps) < 2:
            return
        tilts = []  # of each scan, without its heading
        for submap in submaps:
            r = rotation(submap.pose)
            tilts.append(about_z(-np.arctan2(r[1, 0], r[0, 0])) @ r)
        grids = np.array([describe(points(s.index) @ tilt.T, self.max_range) for s, tilt in zip(submaps, tilts)])
        seen = np.linalg.norm(grids, axis=1) > 0
        spectra, seen_spectra = np.fft.rfft(grids, axis=2), np.fft.rfft(seen.astype(float), axis=1)
        places = np.array([s.pose[:3] for s in submaps])
        travel = np.concatenate([[0.0], np.cumsum(np.linalg.norm(np.diff(places, axis=0), axis=1))])

        candidates = []
        for j in range(len(submaps)):
            way = travel[j] - travel[:j]
            apart = np.linalg.norm(places[:j] - places[j], axis=1)
            earlier = np.flatnonzero((way >= self.min_travel) & (apart <= SAME_PLACE_M + self.max_drift * way))
            if len(earlier) == 0:
                continue
            # At every heading: the mean cosine of the columns, over those that either of the two has seen.
            alike = np.fft.irfft((spectra[earlier] * spectra[j].conj()).sum(axis=1), SECTORS, axis=1)
            both = np.fft.irfft(seen_spectra[earlier] * seen_spectra[j].conj(), SECTORS, axis=1)
            either = seen[earlier].sum(axis=1)[:, None] + seen[j].sum() - both
            distance = 1.0 - alike / np.maximum(either, 1.0)
            best, shift = np.unravel_index(np.argmin(distance), distance.shape)
            candidates.append((distance[best, shift], int(earlier[best]), j, int(shift)))

        index = [s.index for s in submaps]
        taken = [tuple(pair) for pair in loops]
        before = {(a, b) for a, b, _ in self.proposed}  # in ROS 2 this is called again during the drive
        for distance, i, j, shift in sorted(candidates):
            if distance > self.max_distance or len(self.proposed) >= self.max_loops:
                break
            pair = (index[i], index[j])
            if pair in before or any(abs(pair[0] - a) <= APART and abs(pair[1] - b) <= APART for a, b in taken):
                continue
            taken.append(pair)
            turn = tilts[i].T @ about_z(2 * np.pi * shift / SECTORS) @ tilts[j]
            self.proposed.append([*pair, round(float(distance), 3)])
            yield Loop(*pair, [0.0, 0.0, 0.0, *quaternion(turn)], self.search_radius_m)

    def finish(self, summary):
        return {'proposed': self.proposed}
