"""Refuse an update whose height disagrees with the store before it joins the map.

A session is placed in the store by one rigid transform from its anchor, so vertical drift of
its odometry reaches the map: a lifelong NCLT session climbed 5 m above the earlier sessions
in its last 100 s (docs/roadmap/long-term-mapping-2026-11.md, "Vertical drift in the lifelong
store"). Before such a session is committed, its submap positions are compared with those of
the stored sessions where the paths overlap.

Most of that drift is a tilt of the session's anchor: registered over its first few keyframes,
roll and pitch are weakly constrained, and 0.25-1.75 degrees amount to metres at the far end.
:func:`correct` fits one rotation (roll, pitch about the first submap) and height offset to the
overlap of the whole session; on NCLT sessions the fit had not seen it brought the updates above
1.0 m (95th percentile of |dz|) from three of five to one ("Check of the tilt and height
correction on sessions the chain has not used").

A rigid correction cannot remove drift that grows inside the session (2012-03-31 climbs 5 m in
its last 100 s). :func:`profile` then lowers each submap by a height offset that is piecewise
linear in submap order, with knots every PROFILE_SPACING submaps, fitted robustly to the height
differences of the compared submaps. The corrected poses are written
as ``store_submap_poses.npy``, which take precedence over the rigid transform (lidarslam.store).

A short overlap does not fix a tilt: fitted on 20 submaps at the end of an Oxford Spires update,
it turned the session by 3.25 degrees and put it 1.5 m off where it did not overlap. Below
SHORT_OVERLAP compared submaps :func:`correct` therefore only shifts the session by minus their
median height difference (from MIN_OFFSET compared submaps) and :func:`profile` fits nothing; on
Oxford Spires chains the fit had not seen this lowered the vertical error of the three updates
it applied to from 0.127 to 0.058 m (median) and raised none (roadmap, "Only a height offset when
the overlap is short").

Paths overlap little when a session drives other streets than the store: on NCLT, update
sessions that overlapped the base path in 0-2 submaps went in uncorrected and unchecked, one
3.35 m off. :func:`ground_reference` therefore also compares the ground each submap saw with
the stored ground under it, wherever the two saw the same ground: the submap's points within
GROUND_BAND_M of the lowest in their GROUND_COLUMN_M column, each against the stored ground
point (taken the same way) within GROUND_RADIUS_M across nearest in height (a level LEVEL_GAP_M
or more away is another level), give the submap one height difference (their median, from
GROUND_MIN_POINTS). The fits and the check use these with the path differences. Against all the
stored points instead, ground a session put metres off found walls and trees at its height: on
the NCLT lifelong chain that fitted 2012-03-31 to the wrong tilt and let it in 6 m off.

At the edge of the stored map a submap has stored ground under a few percent of its own ground
only. On Oxford Spires (Keble 05) such submaps read a metre too low and the profile held that
value for 70 submaps beyond the edge; on NCLT they catch real drift, and neither leaving them out
nor bounding how fast the profile follows them told the two apart (roadmap, "Ground comparisons
that see little of the stored ground", "A bound on how fast the height profile changes").
:func:`profile` follows them and reports the stretches it moves on them alone
(:func:`unverified_stretches`).
"""

from __future__ import annotations

from pathlib import Path
from typing import Any

import numpy as np

from lidarslam import _core
from lidarslam.relocalization import tracked_poses

RADIUS_M = 1.5
MIN_NEIGHBOURS = 3
LEVEL_GAP_M = 2.0  # stored heights near a position further apart than this are separate levels
MIN_COMPARED = 20
SHORT_OVERLAP = 50  # below this many compared submaps: a height offset only, no tilt or profile
MIN_OFFSET = 10  # compared submaps a height offset needs
TILT_STEP_DEG = 0.25
MAX_TILT_DEG = 4.0
MIN_KEPT = 0.8  # a tilt must keep this share of the compared submaps
PROFILE_SPACING = 30  # submaps between the knots of a height profile
PROFILE_MIN = 10  # compared submaps a knot needs
PROFILE_HUBER_M = 0.3  # residuals beyond this get Huber weights in the profile fit
GROUND_COLUMN_M = 1.0  # ground: the lowest points of columns this wide
GROUND_BAND_M = 0.3  # ... and those this far above them
GROUND_RADIUS_M = 0.3  # a ground point compares with stored points this close across
GROUND_NEIGHBOURS = 64  # stored points searched per ground point
GROUND_BATCH = 5000  # ground points compared at a time: about 3 kB each
GROUND_MIN_POINTS = 50  # ground points a submap's height difference needs
GROUND_SEEN_SHARE = 0.1  # share of its ground points compared that verifies a submap's height
UNVERIFIED_SHIFT_M = 0.2  # movement of a stretch without such submaps that is reported


def submap_poses(directories, transforms) -> list[np.ndarray]:
    """The store-frame submap poses of each session (N x 4 x 4), as export places them."""
    directories = [str(directory) for directory in directories]
    poses = [tracked_poses(directory) for directory in directories]
    sessions = _core.store_submap_poses(
        directories, [np.asarray(t, dtype=float) for t in transforms], poses)
    return [np.array(session, dtype=float).reshape(-1, 4, 4) for session in sessions]


def submap_positions(directories, transforms) -> list[np.ndarray]:
    """The store-frame submap positions of each session (N x 3), as export places them."""
    return [poses[:, :3, 3] for poses in submap_poses(directories, transforms)]


class HeightReference:
    """Reference submap positions indexed once in an XY grid of ``radius`` cells."""

    def __init__(self, reference: np.ndarray, radius: float = RADIUS_M,
                 min_neighbours: int = MIN_NEIGHBOURS):
        self.reference = np.asarray(reference, dtype=float).reshape(-1, 3)
        self.radius = radius
        self.min_neighbours = min_neighbours
        cells = np.floor(self.reference[:, :2] / radius).astype(np.int64)
        self._low = cells.min(axis=0) - 1 if len(cells) else np.zeros(2, dtype=np.int64)
        self._size = cells.max(axis=0) - self._low + 2 if len(cells) else np.ones(2, dtype=int)
        keys = self._keys(cells)
        self._order = np.argsort(keys, kind='stable')  # the references, cell by cell
        self._cells, self._starts, self._counts = np.unique(
            keys[self._order], return_index=True, return_counts=True)

    def _keys(self, cells: np.ndarray) -> np.ndarray:
        """One integer per cell of the grid; -1 outside it."""
        at = cells - self._low
        inside = np.all((at >= 0) & (at < self._size), axis=-1)
        return np.where(inside, at[..., 0] * self._size[1] + at[..., 1], -1)

    def _pairs(self, update: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        """The pairs (update index, reference index) within ``radius`` across."""
        if not len(self._cells) or not len(update):
            return np.zeros(0, dtype=np.int64), np.zeros(0, dtype=np.int64)
        around = np.array([(dx, dy) for dx in (-1, 0, 1) for dy in (-1, 0, 1)])
        keys = self._keys(np.floor(update[:, None, :2] / self.radius).astype(np.int64) + around)
        at = np.minimum(np.searchsorted(self._cells, keys), len(self._cells) - 1)
        owner, neighbour = np.nonzero(self._cells[at] == keys)
        at = at[owner, neighbour]
        counts = self._counts[at]
        first = np.repeat(self._starts[at] - np.r_[0, np.cumsum(counts)[:-1]], counts)
        near = self._order[first + np.arange(len(first))]
        owner = np.repeat(owner, counts)
        offsets = self.reference[near, :2] - update[owner, :2]
        close = np.sum(offsets ** 2, axis=1) <= self.radius * self.radius
        return owner[close], near[close]

    def differences(self, update: np.ndarray, with_index: bool = False):
        """For each update position with at least ``min_neighbours`` reference positions within
        ``radius`` (XY): its height minus their median height (and, ``with_index``, the indices
        of those positions). Reference heights there that are more than LEVEL_GAP_M apart are
        separate levels; the median is that of the level (of at least ``min_neighbours``) nearest
        the position."""
        update = np.asarray(update, dtype=float).reshape(-1, 3)
        owner, near = self._pairs(update)
        heights = self.reference[near, 2]
        order = np.lexsort((heights, owner))
        owner, heights = owner[order], heights[order]
        # Where the stored paths pass under and over a place (a bridge, a gallery, a floor
        # above), their heights form levels; compare with the level nearest the position.
        starts = np.flatnonzero(np.r_[True, (np.diff(owner) != 0) |
                                      (np.diff(heights) > LEVEL_GAP_M)][:len(owner)])
        sizes = np.diff(np.r_[starts, len(owner)])
        starts, sizes = starts[sizes >= self.min_neighbours], sizes[sizes >= self.min_neighbours]
        medians = (heights[starts + (sizes - 1) // 2] + heights[starts + sizes // 2]) / 2.0
        owner = owner[starts]
        order = np.lexsort((np.abs(medians - update[owner, 2]), owner))
        nearest = order[np.r_[True, np.diff(owner[order]) != 0][:len(order)]]
        indices = owner[nearest].astype(np.int64)
        differences = update[indices, 2] - medians[nearest]
        return (differences, indices) if with_index else differences


def height_differences(reference: np.ndarray, update: np.ndarray, radius: float = RADIUS_M,
                       min_neighbours: int = MIN_NEIGHBOURS) -> np.ndarray:
    """For each update position with at least ``min_neighbours`` reference positions within
    ``radius`` (XY): its height minus their median height."""
    return HeightReference(reference, radius, min_neighbours).differences(update)


class GroundReference:
    """The ground each update submap saw: one point in the submap's frame (``local``, N x 3) and
    the stored ground's height under it (``height``), for submap ``index``, and the ``share`` of
    its ground points that were compared (1 when not given). Under other submap poses (a
    correction, a height profile) the point moves with its submap."""

    def __init__(self, index: np.ndarray, local: np.ndarray, height: np.ndarray,
                 share: np.ndarray | None = None):
        self.index = np.asarray(index, dtype=np.int64)
        self.local = np.asarray(local, dtype=float).reshape(-1, 3)
        self.height = np.asarray(height, dtype=float)
        self.share = np.ones(len(self.index)) if share is None else np.asarray(share, dtype=float)

    def __len__(self) -> int:
        return len(self.index)

    def differences(self, poses: np.ndarray, correction: np.ndarray | None = None,
                    lowering: np.ndarray | None = None) -> tuple[np.ndarray, np.ndarray]:
        """The height differences (and submap indices) with the submaps at ``poses`` (N x 4 x 4),
        corrected by ``correction`` (4 x 4, store frame) and lowered by ``lowering[i]``."""
        if not len(self):
            return np.zeros(0), self.index
        pose = np.asarray(poses, dtype=float)[self.index]
        xyz = np.einsum('nij,nj->ni', pose[:, :3, :3], self.local) + pose[:, :3, 3]
        if correction is not None:
            xyz = xyz @ np.asarray(correction)[:3, :3].T + np.asarray(correction)[:3, 3]
        z = xyz[:, 2]
        if lowering is not None:
            z = z - np.asarray(lowering, dtype=float)[self.index]
        return z - self.height, self.index


def _columns(points: np.ndarray) -> np.ndarray:
    """One integer per point: its GROUND_COLUMN_M column."""
    column = np.floor(points[:, :2] / GROUND_COLUMN_M).astype(np.int64)
    return (column[:, 0] << 32) + column[:, 1]


def ground_points(points: np.ndarray) -> np.ndarray:
    """Mask of the ``points`` within GROUND_BAND_M of the lowest in their GROUND_COLUMN_M
    column."""
    columns, inverse = np.unique(_columns(points), return_inverse=True)
    low = np.full(len(columns), np.inf)
    np.minimum.at(low, inverse.ravel(), points[:, 2])
    return points[:, 2] < low[inverse.ravel()] + GROUND_BAND_M


def ground_differences(stored: np.ndarray, update: np.ndarray, submap: np.ndarray,
                       poses: np.ndarray) -> GroundReference:
    """:class:`GroundReference` of an update session from its points (``update``, store frame,
    from submap ``submap``, placed at ``poses``) against the stored points (``stored``): ground
    against ground."""
    stored = np.asarray(stored, dtype=float).reshape(-1, 3)
    update = np.asarray(update, dtype=float).reshape(-1, 3)
    empty = GroundReference(np.zeros(0), np.zeros((0, 3)), np.zeros(0))
    if not len(stored) or not len(update):
        return empty
    ground = ground_points(update)
    points, owner = update[ground], np.asarray(submap)[ground]
    lo, hi = _around(update)
    stored = stored[_inside(stored, lo, hi)]
    if not len(stored):
        return empty
    stored = stored[ground_points(stored)]
    return _compare_ground(_tree_differences(stored, points), points, owner, poses)


def _around(points: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """The columns of the points and one more on each side, so that no column is cut."""
    column = np.floor(points[:, :2] / GROUND_COLUMN_M)
    return ((column.min(axis=0) - 1.0) * GROUND_COLUMN_M,
            (column.max(axis=0) + 2.0) * GROUND_COLUMN_M)


def _inside(points: np.ndarray, lo: np.ndarray, hi: np.ndarray) -> np.ndarray:
    return np.all((points[:, :2] >= lo) & (points[:, :2] < hi), axis=1)


def _tree_differences(stored: np.ndarray, points: np.ndarray) -> np.ndarray:
    """The height difference of each of the ground ``points`` to the ``stored`` ground under it,
    NaN without any (``_core.GroundPoints.differences`` for points in memory)."""
    from scipy.spatial import cKDTree
    tree = cKDTree(stored[:, :2])
    k = min(GROUND_NEIGHBOURS, len(stored))
    dz = np.full(len(points), np.nan)
    for start in range(0, len(points), GROUND_BATCH):
        part = points[start:start + GROUND_BATCH]
        distance, index = tree.query(part[:, :2], k=k, distance_upper_bound=GROUND_RADIUS_M)
        distance, index = distance.reshape(len(part), -1), index.reshape(len(part), -1)
        heights = np.where(np.isfinite(distance), stored[np.minimum(index, len(stored) - 1), 2],
                           np.inf)
        diff = part[:, 2:3] - heights
        best = diff[np.arange(len(part)), np.argmin(np.abs(diff), axis=1)]
        dz[start:start + len(part)] = np.where(np.abs(best) < LEVEL_GAP_M, best, np.nan)
    return dz


def _compare_ground(dz: np.ndarray, points: np.ndarray, owner: np.ndarray,
                    poses: np.ndarray) -> GroundReference:
    """:func:`ground_differences` of ground ``points`` with the height differences ``dz``."""
    empty = GroundReference(np.zeros(0), np.zeros((0, 3)), np.zeros(0))
    ok = np.isfinite(dz)
    seen = np.bincount(owner, minlength=1)  # the ground points of each submap, compared or not
    points, owner, dz = points[ok], owner[ok], dz[ok]
    poses = np.asarray(poses, dtype=float)
    index, local, height, share = [], [], [], []
    order = np.argsort(owner, kind='stable')
    owners, starts = np.unique(owner[order], return_index=True)
    for k, part in zip(owners.tolist(), np.split(order, starts[1:])):
        if len(part) < GROUND_MIN_POINTS or k >= len(poses):
            continue
        centre = points[part].mean(axis=0)
        index.append(k)
        local.append(np.linalg.solve(poses[k], np.r_[centre, 1.0])[:3])
        height.append(centre[2] - float(np.median(dz[part])))
        share.append(len(part) / seen[k])
    if not index:
        return empty
    return GroundReference(np.array(index), np.array(local), np.array(height), np.array(share))


class StoredGround:
    """The stored ground around a session (``_core.GroundPoints``), read once for all
    the steps that place the session (:func:`correct`, :func:`profile`, :func:`check`): they move
    it by far less than MARGIN_M across. A box beyond what was read is read again."""

    MARGIN_M = 10.0

    def __init__(self, aligned):
        self._directories = [str(path) for path, _ in aligned]
        self._transforms = [np.asarray(t, dtype=float) for _, t in aligned]
        self._box = self._ground = None

    def around(self, lo: np.ndarray, hi: np.ndarray):
        """The ground in the box, and up to a margin around it; None without any."""
        if self._box is None or np.any(lo < self._box[0]) or np.any(hi > self._box[1]):
            self._ground = None
            self._box = lo, hi = lo - self.MARGIN_M, hi + self.MARGIN_M
            ground = _core.GroundPoints(GROUND_COLUMN_M, GROUND_BAND_M)
            _core.store_point_chunks(
                self._directories, lambda chunk: ground.add(chunk['xyz'], chunk['state'], lo, hi),
                transforms=self._transforms,
                optimized_poses=[tracked_poses(path) for path in self._directories])
            ground.index(GROUND_RADIUS_M)
            self._ground = ground if len(ground) else None
        return self._ground


def ground_reference(aligned, directory: str | Path, transform,
                     stored: StoredGround | None = None) -> GroundReference | None:
    """:func:`ground_differences` of the written session in ``directory`` (store transform
    ``transform``) against the kept points of the aligned stored sessions; None when a session
    has no stored submaps to read. The points are read in pieces, and only the ground is held.
    ``stored``: the :class:`StoredGround` of ``aligned``, to read it once for several calls."""
    directories = [str(path) for path, _ in aligned] + [str(directory)]
    if not hasattr(_core, 'store_point_chunks') or not all(
            (Path(path) / 'submaps.bin').is_file() for path in directories):
        return None
    transform = np.asarray(transform, dtype=float)
    optimized = tracked_poses(directory)
    empty = GroundReference(np.zeros(0), np.zeros((0, 3)), np.zeros(0))

    def visit_update(visit):
        _core.store_point_chunks([str(directory)], visit, transforms=[transform],
                                 optimized_poses=[optimized])

    # The update is read twice, to know the lowest points before choosing the ground: a long
    # session's ground is too much to hold.
    lowest, corners = _core.LowestPoints(GROUND_COLUMN_M, GROUND_BAND_M), []

    def add_update(chunk):
        lowest.add(chunk['xyz'])
        corners.append(_around(chunk['xyz'].astype(float)))

    visit_update(add_update)
    if not len(lowest):
        return empty
    lo = np.min([corner[0] for corner in corners], axis=0)
    hi = np.max([corner[1] for corner in corners], axis=0)
    ground = (stored or StoredGround(aligned)).around(lo, hi)
    if ground is None:
        return empty
    poses = submap_poses([str(directory)], [transform])[0]
    parts = []

    def compare(chunk):  # a chunk has whole submaps
        kept = lowest.ground(chunk['xyz'])
        points = chunk['xyz'][kept].astype(float)
        dz = ground.differences(points, GROUND_NEIGHBOURS, LEVEL_GAP_M)
        parts.append(_compare_ground(dz, points, chunk['submap'][kept], poses))

    visit_update(compare)
    return GroundReference(*(np.concatenate([getattr(part, name) for part in parts])
                             for name in ('index', 'local', 'height', 'share')))


def _differences(index: HeightReference, update: np.ndarray, ground=None,
                 correction: np.ndarray | None = None, lowering: np.ndarray | None = None
                 ) -> tuple[np.ndarray, np.ndarray]:
    """The path height differences of ``update`` (positions) and, with ``ground`` (a
    :class:`GroundReference` and the update's submap poses), the ground ones, with their submap
    indices, ordered by submap."""
    positions = np.asarray(update, dtype=float).reshape(-1, 3)
    if correction is not None:
        positions = positions @ correction[:3, :3].T + correction[:3, 3]
    if lowering is not None:
        positions = positions - np.outer(lowering, [0.0, 0.0, 1.0])
    d, i = index.differences(positions, with_index=True)
    if ground is not None:
        reference, poses = ground
        gd, gi = reference.differences(poses, correction, lowering)
        d, i = np.r_[d, gd], np.r_[i, gi]
        order = np.argsort(i, kind='stable')
        d, i = d[order], i[order]
    return d, i


def tilt_matrix(roll: float, pitch: float, offset: float, about) -> np.ndarray:
    """The store-frame correction (4 x 4): rotate by ``roll`` and ``pitch`` (radians, one
    rotation vector about x and y) about ``about``, then lower by ``offset`` metres."""
    from scipy.spatial.transform import Rotation
    about = np.asarray(about, dtype=float)
    correction = np.eye(4)
    correction[:3, :3] = Rotation.from_rotvec([roll, pitch, 0.0]).as_matrix()
    correction[:3, 3] = about - correction[:3, :3] @ about - [0.0, 0.0, offset]
    return correction


def fit_tilt(reference: np.ndarray, update: np.ndarray, ground=None) -> dict[str, Any] | None:
    """The roll and pitch (TILT_STEP_DEG grid within MAX_TILT_DEG, about the first update
    position, keeping MIN_KEPT of the compared positions) and height offset (the median dz after
    the tilt) that minimise the 95th percentile of |dz - median dz|. None with fewer than
    MIN_COMPARED compared positions. ``ground``: a :class:`GroundReference` and the update's
    submap poses, compared too."""
    update = np.asarray(update, dtype=float).reshape(-1, 3)
    index = HeightReference(reference)
    before, _ = _differences(index, update, ground)
    if len(before) < MIN_COMPARED:
        return None
    grid = np.radians(np.arange(-MAX_TILT_DEG, MAX_TILT_DEG + 1e-9, TILT_STEP_DEG))
    best = None
    for roll in grid:
        for pitch in grid:
            tilt = tilt_matrix(roll, pitch, 0.0, update[0])
            d, _ = _differences(index, update, ground, tilt)
            if len(d) < MIN_KEPT * len(before):
                continue
            median = float(np.median(d))
            score = float(np.percentile(np.abs(d - median), 95))
            if best is None or score < best[0]:
                best = (score, float(roll), float(pitch), median)
    _, roll, pitch, offset = best
    correction = tilt_matrix(roll, pitch, offset, update[0])
    after, _ = _differences(index, update, ground, correction)
    return {'roll_deg': round(float(np.degrees(roll)), 2),
            'pitch_deg': round(float(np.degrees(pitch)), 2), 'offset_m': round(offset, 3),
            'compared_submaps': int(len(before)),
            'p95_abs_dz_before_m': round(float(np.percentile(np.abs(before), 95)), 3),
            'p95_abs_dz_after_m': round(float(np.percentile(np.abs(after), 95)), 3),
            'correction': correction}


def fit_correction(reference: np.ndarray, update: np.ndarray,
                   ground=None) -> dict[str, Any] | None:
    """:func:`fit_tilt` when at least SHORT_OVERLAP update positions are compared; with
    MIN_OFFSET to SHORT_OVERLAP - 1, only a height offset (minus their median height difference;
    ``offset_only``); with fewer, None."""
    update = np.asarray(update, dtype=float).reshape(-1, 3)
    index = HeightReference(reference)
    before, _ = _differences(index, update, ground)
    if len(before) >= SHORT_OVERLAP:
        return fit_tilt(reference, update, ground)
    if len(before) < MIN_OFFSET:
        return None
    offset = float(np.median(before))
    correction = tilt_matrix(0.0, 0.0, offset, update[0])
    after, _ = _differences(index, update, ground, correction)
    return {'roll_deg': 0.0, 'pitch_deg': 0.0, 'offset_m': round(offset, 3), 'offset_only': True,
            'compared_submaps': int(len(before)),
            'p95_abs_dz_before_m': round(float(np.percentile(np.abs(before), 95)), 3),
            'p95_abs_dz_after_m': round(float(np.percentile(np.abs(after), 95)), 3),
            'correction': correction}


def correct(aligned, directory: str | Path, transform,
            stored: StoredGround | None = None) -> dict[str, Any]:
    """Fits :func:`fit_correction` for the written session in ``directory`` (store transform
    ``transform``) against the aligned stored sessions. ``store_from_session`` is the corrected
    transform (``transform`` when too few submaps overlap: ``corrected`` is then False)."""
    directories = [path for path, _ in aligned] + [str(directory)]
    poses = submap_poses(directories, [t for _, t in aligned] + [transform])
    reference = ground_reference(aligned, directory, transform, stored)
    fit = fit_correction(np.concatenate([p[:, :3, 3] for p in poses[:-1]]), poses[-1][:, :3, 3],
                         None if reference is None else (reference, poses[-1]))
    transform = np.asarray(transform, dtype=float)
    if fit is None:
        return {'corrected': False, 'store_from_session': transform.tolist()}
    correction = fit.pop('correction')
    return {'corrected': True, **fit, 'store_from_session': (correction @ transform).tolist()}


def fit_profile(reference: np.ndarray, update: np.ndarray,
                ground=None) -> dict[str, Any] | None:
    """The height offset of each update position (see the module docstring): piecewise linear
    between knots (every PROFILE_SPACING positions, within the compared stretch) with at least
    PROFILE_MIN compared positions within PROFILE_SPACING, constant beyond the outer ones,
    fitted to the compared height differences by least squares with Huber weights
    (PROFILE_HUBER_M). None with fewer than MIN_COMPARED compared positions or no knot."""
    update = np.asarray(update, dtype=float).reshape(-1, 3)
    index = HeightReference(reference)
    before, compared = _differences(index, update, ground)
    if len(before) < MIN_COMPARED:
        return None
    # Knots stay within the compared stretch, so the offset is held, not extrapolated, beyond it.
    first, last = int(compared[0]), int(compared[-1])
    knots = sorted({int(np.clip(knot, first, last))
                    for knot in range(0, len(update) + PROFILE_SPACING - 1, PROFILE_SPACING)})
    knots = [knot for knot in knots
             if np.count_nonzero(np.abs(compared - knot) <= PROFILE_SPACING) >= PROFILE_MIN]
    if not knots:
        return None

    def basis(positions):
        return np.stack([np.interp(positions, knots, np.eye(len(knots))[k])
                         for k in range(len(knots))], axis=1)

    design = basis(compared)
    weights = np.ones(len(before))
    for _ in range(10):
        root = np.sqrt(weights)[:, None]
        values = np.linalg.lstsq(design * root, before * root[:, 0], rcond=None)[0]
        residual = np.abs(design @ values - before)
        weights = np.minimum(1.0, PROFILE_HUBER_M / np.maximum(residual, 1e-9))
    offsets = basis(np.arange(len(update))) @ values
    after, _ = _differences(index, update, ground, lowering=offsets)
    return {'knots': len(knots), 'compared_submaps': int(len(before)),
            'max_abs_offset_m': round(float(np.max(np.abs(offsets))), 3),
            'p95_abs_dz_before_m': round(float(np.percentile(np.abs(before), 95)), 3),
            'p95_abs_dz_after_m': round(float(np.percentile(np.abs(after), 95)), 3),
            'offsets': offsets}


def unverified_stretches(offsets: np.ndarray, verified: np.ndarray) -> list[dict[str, Any]]:
    """The runs of submaps without a ``verified`` one that the height ``offsets`` move by more than
    UNVERIFIED_SHIFT_M from where the verified submaps at their ends put them (a line from one to
    the other; the one there is at an end of the session)."""
    offsets = np.asarray(offsets, dtype=float)
    verified = np.unique(np.asarray(verified, dtype=np.int64))
    if not len(verified):
        return []
    submaps = np.arange(len(offsets))
    moved = np.interp(submaps, verified, offsets[verified]) - offsets
    unverified = np.setdiff1d(submaps, verified)
    stretches = []
    for run in np.split(unverified, np.flatnonzero(np.diff(unverified) > 1) + 1):
        if len(run) and np.abs(moved[run]).max() > UNVERIFIED_SHIFT_M:
            shift = float(moved[run][np.argmax(np.abs(moved[run]))])
            stretches.append({'first_submap': int(run[0]), 'last_submap': int(run[-1]),
                              'raised_m': round(shift, 3)})
    return stretches


def profile(aligned, directory: str | Path, transform,
            stored: StoredGround | None = None) -> dict[str, Any]:
    """Fits :func:`fit_profile` for the written session in ``directory`` (store transform
    ``transform``) against the aligned stored sessions and writes the lowered submap poses to
    ``store_submap_poses.npy`` there. ``corrected`` is False (nothing written) when fewer than
    SHORT_OVERLAP submaps are compared or the fit returns None. ``unverified_stretches`` lists
    the submaps it moves on little ground (:func:`unverified_stretches`)."""
    directories = [path for path, _ in aligned] + [str(directory)]
    poses = submap_poses(directories, [t for _, t in aligned] + [transform])
    reference = np.concatenate([p[:, :3, 3] for p in poses[:-1]])
    ground = ground_reference(aligned, directory, transform, stored)
    ground = None if ground is None else (ground, poses[-1])
    compared, _ = _differences(HeightReference(reference), poses[-1][:, :3, 3], ground)
    if len(compared) < SHORT_OVERLAP:
        return {'corrected': False, 'short_overlap': True}
    fit = fit_profile(reference, poses[-1][:, :3, 3], ground)
    if fit is None:
        return {'corrected': False}
    lowered = poses[-1].copy()
    offsets = fit.pop('offsets')
    verified = HeightReference(reference).differences(poses[-1][:, :3, 3], with_index=True)[1]
    if ground is not None:
        verified = np.r_[verified, ground[0].index[ground[0].share >= GROUND_SEEN_SHARE]]
    fit['unverified_stretches'] = unverified_stretches(offsets, verified)
    lowered[:, 2, 3] -= offsets
    np.save(Path(directory) / 'store_submap_poses.npy', lowered, allow_pickle=False)
    return {'corrected': True, **fit}


def check(aligned, directory: str | Path, transform, limit: float,
          stored: StoredGround | None = None) -> dict[str, Any]:
    """Compares the written session in ``directory`` (store transform ``transform``) with the
    aligned stored sessions. ``refused`` when at least MIN_COMPARED submaps overlap and the 95th
    percentile of their |height difference| exceeds ``limit`` metres."""
    directories = [path for path, _ in aligned] + [str(directory)]
    transforms = [t for _, t in aligned] + [transform]
    poses = submap_poses(directories, transforms)
    ground = ground_reference(aligned, directory, transform, stored)
    reference = HeightReference(np.concatenate([p[:, :3, 3] for p in poses[:-1]]))
    differences, _ = _differences(reference, poses[-1][:, :3, 3],
                                  None if ground is None else (ground, poses[-1]))
    result: dict[str, Any] = {'compared_submaps': int(len(differences)), 'limit_m': limit,
                              'refused': False}
    if ground is not None:
        result['compared_ground_submaps'] = int(len(ground))
    if len(differences):
        result['median_dz_m'] = round(float(np.median(differences)), 3)
        result['p95_abs_dz_m'] = round(float(np.percentile(np.abs(differences), 95)), 3)
        result['refused'] = (len(differences) >= MIN_COMPARED and
                             result['p95_abs_dz_m'] > limit)
    return result
