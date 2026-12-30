"""Which parts of a map store last: one vote per session for every stored voxel.

The export of a store (the *live* map) is the place as the latest session that looked left it: a
car parked during that session is in it. This module asks all sessions instead. For every
store-frame voxel each session votes at most once:

* **occupied**: the session mapped a surface within ``match_m`` of it (sessions disagree by some
  tenths of a metre, so the same wall is not always in the same voxel);
* **free**: it did not, and its rays passed through the voxel by the rule that removes voxels
  (``live --detect-changes``). Voxels of earlier sessions are judged by the session's saved change
  evidence, voxels of later ones by tracing its stored submaps from their origins;
* no vote: it did not look. That says nothing about the voxel.

One vote per session, not one per ray: a session that stood somewhere for a minute does not outvote
three that drove past. The votes class a voxel as ``PERSISTENT``, ``TRANSIENT`` or ``UNDECIDED``
three that drove past. The votes class a voxel as ``PERSISTENT``, ``TRANSIENT`` or
``UNDECIDED`` (only one session voted), and :meth:`lidarslam.store.Store.export` with
``layer='persistent'`` leaves the transient ones out. Nothing in the store changes.

from __future__ import annotations

from typing import Any

import numpy as np

from lidarslam import _core
from lidarslam.map_edits import KEPT, KEPT_BY_EDIT, REMOVED_BY_EDIT, VOXEL_M, _keys, _voxels

UNDECIDED, PERSISTENT, TRANSIENT = 0, 1, 2
MAX_SESSIONS = 64  # one bit each; of a longer store the latest vote
_BITS = np.array([bin(octet).count('1') for octet in range(256)], dtype=np.uint8)
_TARGETS_AT_ONCE = 5  # sessions whose voxels are held while an earlier session is traced

DEFAULTS = {
    'match_m': 0.3,
    # Least share of occupied votes of a persistent voxel.
    'min_share': 0.5,
    # Only the latest votes on a voxel count (0: all). A wall built last month is outvoted by the
    # year before it otherwise.
    'latest_votes': 0,
}


def _near(points: np.ndarray, queries: np.ndarray, radius: float) -> np.ndarray:
    """Which ``queries`` have one of ``points`` within ``radius``."""
    from scipy.spatial import cKDTree

    if not len(points) or not len(queries):
        return np.zeros(len(queries), dtype=bool)
    distance, _ = cKDTree(points, balanced_tree=False, compact_nodes=False).query(
        queries, distance_upper_bound=radius + 1e-9, workers=-1)
    return np.isfinite(distance)


def _free_centers(rows: np.ndarray, poses: list[np.ndarray]) -> np.ndarray:
    """Store-frame centres of the voxels the evidence ``rows`` (``references`` already replaced by
    indices into ``poses``) decided to remove."""
    rows = rows[rows[:, 8] == 2]
    centers = np.zeros((len(rows), 3))
    for session in np.unique(rows[:, 0]):
        of = rows[:, 0] == session
        placed = poses[session][rows[of, 1]]
        local = (rows[of, 2:5] + 0.5) * VOXEL_M
        centers[of] = np.einsum('nij,nj->ni', placed[:, :3, :3], local) + placed[:, :3, 3]
    return centers


def _saved_free(store: Any, sessions: list[dict[str, Any]], voter: int,
                poses: list[np.ndarray]) -> np.ndarray:
    """What session ``voter`` saw free of the earlier ones, from its change evidence."""
    from lidarslam.map_changes import EVIDENCE_FILE

    if not sessions[voter].get('map_change_evidence'):
        return np.zeros((0, 3))
    index = {entry['id']: i for i, entry in enumerate(sessions)}
    with np.load(store.session_dir(sessions[voter]['id']) / EVIDENCE_FILE,
                 allow_pickle=False) as saved:
        rows = np.array(saved['rows'][saved['rows'][:, 8] == 2])
        # A reference that is not among ``sessions`` (rolled back or too old) has no votes here.
        references = np.array([index.get(name, -1) for name in saved['references'].tolist()],
                              dtype=np.int64)
    rows[:, 0] = references[rows[:, 0]]
    return _free_centers(rows[rows[:, 0] >= 0], poses)


def _traced_free(directories: list[str], voter: int, targets: list[int], poses: list[np.ndarray],
                 xyz: np.ndarray, submap: np.ndarray) -> np.ndarray:
    """What the stored points of session ``voter`` see free of the voxels of ``targets``, each
    submap traced from its origin."""
    centers = []
    starts = np.flatnonzero(np.r_[True, submap[1:] != submap[:-1]]) if len(submap) else []
    for first in range(0, len(targets), _TARGETS_AT_ONCE):
        some = targets[first:first + _TARGETS_AT_ONCE]
        evidence = _core.MapChangeEvidence([directories[t] for t in some],
                                           [list(poses[t]) for t in some])
        for start, stop in zip(starts, np.r_[starts[1:], len(submap)]):
            evidence.observe(poses[voter][submap[start]][:3, 3],
                             np.ascontiguousarray(xyz[start:stop], dtype='f4'))
        rows = evidence.rows()
        rows = np.array(rows[rows[:, 8] == 2])
        rows[:, 0] = np.array(some)[rows[:, 0]]
        centers.append(_free_centers(rows, poses))
    return np.concatenate(centers) if centers else np.zeros((0, 3))


def votes(store: Any, sessions: list[dict[str, Any]] | None = None,
          points: dict[str, np.ndarray] | None = None, match_m: float = DEFAULTS['match_m']
          ) -> dict[str, np.ndarray]:
    """The votes of ``sessions`` (by default all of the map, at most the latest
    :data:`MAX_SESSIONS`) on every voxel one of them has a point in: ``keys`` (sorted voxel keys),
    ``occupied`` and ``free`` (bit ``i``: session ``i`` of ``sessions``).

    ``points`` are the store points of exactly these sessions, when they are at hand. A point
    counts as seen whether or not a later session removed it, but not one an edit removed."""
    from lidarslam.relocalization import tracked_poses

    if sessions is None:
        sessions = store.map_sessions[-MAX_SESSIONS:]
    if len(sessions) > MAX_SESSIONS:
        raise ValueError(f'at most {MAX_SESSIONS} sessions can vote')
    if points is None:
        dirs, extra = store._session_args(sessions)
        points = _core.store_points(dirs, **extra)
    transforms = dict(store._aligned_sessions())
    directories = [str(store.session_dir(entry['id'])) for entry in sessions]
    poses = [np.asarray(p, dtype=float).reshape(-1, 4, 4) for p in _core.StoreRelocalizer(
        directories, [transforms[d] for d in directories], [{}] * len(directories),
        [tracked_poses(d) for d in directories]).session_poses()]

    seen = np.flatnonzero(points['state'] != REMOVED_BY_EDIT)
    owner = points['session'][seen]
    point_keys = _keys(points['voxel'][seen])
    keys = np.unique(point_keys)
    centers = (_voxels(keys) + 0.5) * VOXEL_M
    occupied = np.zeros(len(keys), dtype=np.uint64)
    free = np.zeros(len(keys), dtype=np.uint64)
    for voter in range(len(sessions)):
        bit = np.uint64(1) << np.uint64(voter)
        own = seen[owner == voter]
        shown = _near((_voxels(np.unique(point_keys[owner == voter])) + 0.5) * VOXEL_M, centers,
                      match_m)
        occupied[shown] |= bit
        through = np.concatenate([
            _saved_free(store, sessions, voter, poses),
            _traced_free(directories, voter, list(range(voter + 1, len(sessions))), poses,
                         points['xyz'][own], points['submap'][own])])
        rest = np.flatnonzero(~shown)
        free[rest[_near(through, centers[rest], VOXEL_M)]] |= bit
    return {'keys': keys, 'occupied': occupied, 'free': free}


def _count(masks: np.ndarray) -> np.ndarray:
    """The number of set bits of every mask (``numpy.bitwise_count`` needs NumPy 2)."""
    octets = np.ascontiguousarray(masks, dtype=np.uint64).view(np.uint8).reshape(-1, 8)
    return _BITS[octets].sum(axis=1, dtype=np.int64)


def _latest(voted: np.ndarray, count: int) -> np.ndarray:
    """The ``count`` highest set bits of every mask."""
    rest = voted.copy()
    for _ in range(count):
        # Clear the highest set bit.
        high = rest.copy()
        for shift in (1, 2, 4, 8, 16, 32):
            high |= high >> np.uint64(shift)
        rest &= high >> np.uint64(1)
    return voted & ~rest


def classify(occupied: np.ndarray, free: np.ndarray, min_share: float = DEFAULTS['min_share'],
             latest_votes: int = DEFAULTS['latest_votes']) -> np.ndarray:
    """``PERSISTENT``, ``TRANSIENT`` or ``UNDECIDED`` for every voxel, from its vote masks."""
    if latest_votes > 0:
        counted = _latest(occupied | free, latest_votes)
        occupied, free = occupied & counted, free & counted
    yes = _count(occupied)
    total = yes + _count(free)
    kind = np.where(yes >= min_share * total, PERSISTENT, TRANSIENT).astype(np.uint8)
    kind[total < 2] = UNDECIDED
    return kind


def transient_voxels(store: Any, params: dict[str, Any] | None = None
                     ) -> tuple[np.ndarray, dict[str, Any]]:
    """The voxels (N x 3) of the live map that did not last, and a summary. Voxels an edit keeps
    are never among them."""
    settings = {**DEFAULTS, **(params or {})}
    sessions = store.map_sessions[-MAX_SESSIONS:]
    dirs, extra = store._session_args(store.map_sessions)
    points = _core.store_points(dirs, **extra)
    skipped = len(dirs) - len(sessions)
    state = points['state']
    live = np.unique(_keys(points['voxel'][state == KEPT]))
    by_edit = np.unique(_keys(points['voxel'][state == KEPT_BY_EDIT]))
    if skipped:
        recent = points['session'] >= skipped
        points = {name: value[recent] for name, value in points.items()}
        points['session'] = points['session'] - skipped
    counted = votes(store, sessions, points, settings['match_m'])
    kind = classify(counted['occupied'], counted['free'], settings['min_share'],
                    settings['latest_votes'])
    at = np.isin(counted['keys'], live, assume_unique=True)
    gone = np.setdiff1d(counted['keys'][at & (kind == TRANSIENT)], by_edit, assume_unique=True)
    summary = {'sessions': len(sessions), 'live_voxels': int(len(live)),
               'persistent': int((at & (kind == PERSISTENT)).sum()),
               'transient': int(len(gone)), 'undecided': int((at & (kind == UNDECIDED)).sum()),
               'params': settings}
    return _voxels(gone), summary
