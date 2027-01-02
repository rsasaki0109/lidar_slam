"""Bring the latest session of a store back where it was placed off the others (experimental).

``python -m lidarslam store repair STORE``. docs/roadmap/long-term-mapping-2026-11.md, "Repairing a
session that lies off the store".

A session is *off* by the rule of ``store assess``: at least ``max_horizontal_off_cells`` of its
cells with structure lie more than ``inspect_horizontal_offset_m`` across from the map, or more than
``drift_offset_m`` and clearly more than the map's sessions lie off each other. Others are left alone. An off session is aligned in rounds. In each, every fifth submap is registered against
up to eight of the earlier sessions, those that land close to where the submap is now are kept, and
the session's submaps are solved with them; the earlier sessions do not move. The submaps move
across and turn about the vertical only: their heights and tilts were fitted to the stored ground
when the session was added, and the registrations would tilt it until stretches without any swing up
or down.
The next round starts from the result, so a stretch that was out of reach can follow its neighbours.

A registration close to a wrong placement agrees with it, so a round can make a session worse. Its
result is taken only when the session's structure then lies closer to that of all earlier sessions
together (:func:`lidarslam.update_assessment.horizontal_offsets`), in the median and in the mean.
"""

from __future__ import annotations

from functools import lru_cache
from pathlib import Path
import shutil
from typing import Any, Callable

import numpy as np

from lidarslam import _core
from lidarslam.map_changes import EVIDENCE_FILE
from lidarslam.relocalization import tracked_poses
from lidarslam.update_assessment import (DEFAULTS as ASSESS, horizontal_limit, map_spread,
                                         StructureMap)

WINDOWS_FILE = 'keyframe_windows.npz'
POSES_FILE = 'store_submap_poses.npy'
DEFAULTS = {
    'rounds': 3,
    'stride': 5,  # every which submap is registered
    'references': 8,  # against how many earlier sessions, at most
    'max_offset_m': 1.0,  # a registration farther from where the submap is now is not used
    'max_yaw_deg': 3.0,
    'min_gain_m': 0.05,  # by how much the median and the mean offset from the map must both fall
    'min_cells': 10,  # over at least this many cells
    'min_points': 100,  # with at least this many structure points
}

Offsets = dict[tuple[int, int], tuple[float, float, int]]


def is_off(offsets: Offsets, spread: Callable[[], float] = lambda: 0.0) -> bool:
    """Whether a session with these offsets from the map is off, by the rule of ``assess``.
    ``spread``: :func:`lidarslam.update_assessment.map_spread` of the map."""
    lengths = [float(np.hypot(x, y)) for x, y, points in offsets.values()
               if points >= ASSESS['min_structure_points']]
    return horizontal_limit(lengths, spread, ASSESS) is not None


def is_better(before: Offsets, after: Offsets, params: dict[str, Any] = DEFAULTS) -> bool:
    """Whether the placement measured as ``after`` fits the map better than ``before``: over the
    cells measured at both, the median and the mean offset each fall by ``min_gain_m``."""
    def lengths(offsets):
        return {cell: float(np.hypot(x, y)) for cell, (x, y, points) in offsets.items()
                if points >= params['min_points']}
    old, new = lengths(before), lengths(after)
    common = sorted(old.keys() & new.keys())
    if len(common) < params['min_cells']:
        return False
    x, y = (np.array([values[cell] for cell in common]) for values in (old, new))
    return bool(min(np.median(x) - np.median(y), x.mean() - y.mean()) >= params['min_gain_m'])


def _yaw_deg(a: np.ndarray, b: np.ndarray) -> float:
    d = np.arctan2(a[1, 0], a[0, 0]) - np.arctan2(b[1, 0], b[0, 0])
    return float(abs(np.degrees(np.arctan2(np.sin(d), np.cos(d)))))


def _level(solved: np.ndarray, start: np.ndarray) -> np.ndarray:
    """``start`` (N x 4 x 4) with each submap moved across to where ``solved`` has it and turned
    about the vertical as far as there; its height, roll and pitch stay."""
    turn = np.einsum('nij,nkj->nik', solved[:, :3, :3], start[:, :3, :3])
    angle = np.arctan2(turn[:, 1, 0] - turn[:, 0, 1], turn[:, 0, 0] + turn[:, 1, 1])
    c, s, o = np.cos(angle), np.sin(angle), np.zeros(len(angle))
    turn = np.stack([c, -s, o, s, c, o, o, o, o + 1], axis=1).reshape(-1, 3, 3)
    out = start.copy()
    out[:, :3, :3] = turn @ start[:, :3, :3]
    out[:, :2, 3] = solved[:, :2, 3]
    return out


class _Aligner:
    """Session ``target`` (an index) of ``directories`` against the ones before it."""

    def __init__(self, directories, transforms, target, params):
        self.directories, self.transforms = directories, transforms
        self.target, self.params = target, params
        # Evenly spread, the first and the latest among them.
        self.references = sorted(set(np.linspace(
            0, target - 1, min(target, params['references'])).round().astype(int).tolist()))
        windows = np.load(Path(directories[target]) / WINDOWS_FILE, allow_pickle=False)
        self.queries = [(int(key), windows[key]) for key in windows.files
                        if int(key) % params['stride'] == 0]

    def _matcher(self, index):
        windows = np.load(Path(self.directories[index]) / WINDOWS_FILE, allow_pickle=False)
        return _core.StoreRelocalizer(
            [self.directories[index]], [self.transforms[index]], [{}],
            [tracked_poses(self.directories[index])], [sorted(int(k) for k in windows.files)],
            lambda session, submap: windows[str(submap)])

    def round(self, poses: np.ndarray) -> tuple[np.ndarray, int]:
        """The submap poses solved with the registrations from ``poses``, and how many it used."""
        kept = []
        # One earlier session at a time: a matcher keeps every keyframe it has read.
        for reference in self.references:
            matcher = self._matcher(reference)
            for submap, points in self.queries:
                result = matcher.match_with_reference(points, poses[submap])
                if result is None:
                    continue
                pose = np.asarray(result[1])
                if (np.linalg.norm(pose[:3, 3] - poses[submap][:3, 3]) <=
                        self.params['max_offset_m'] and
                        _yaw_deg(pose, poses[submap]) <= self.params['max_yaw_deg']):
                    kept.append((submap, None, pose))
            del matcher
        if not kept:
            return poses, 0
        solved = self._matcher(self.target).optimize_tracking(list(poses), np.eye(4), kept)[0]
        return np.array([np.asarray(pose) for pose in solved]), len(kept)


def _latest(store: Any) -> tuple[list[dict[str, Any]], str]:
    """The sessions of the map, the last of which can be repaired; else a ValueError."""
    sessions = store.map_sessions
    if len(sessions) < 2:
        raise ValueError('the store has no session to compare another with')
    session_id = sessions[-1]['id']
    if store.sessions[-1]['id'] != session_id:
        raise ValueError(f"the latest session {store.sessions[-1]['id']} is not in the store "
                         'frame (it never anchored): there is no placement to repair')
    if sessions[-1].get('driven_submaps') is not None:
        raise ValueError(f'session {session_id} was stored without the submaps the map already '
                         'showed: too little of it is left to align')
    for entry in sessions:
        if not (store.session_dir(entry['id']) / WINDOWS_FILE).is_file():
            raise ValueError(f"session {entry['id']} has no {WINDOWS_FILE} to register")
    return sessions, session_id


def repair(store: Any, params: dict[str, Any] | None = None, log=None) -> dict[str, Any]:
    """Aligns the latest session of ``store`` if it is off, and puts the aligned one in its place.
    Returns what was found and done.

    No file of the session is changed: the aligned one is a new session with the same submaps
    and other poses, which replaces it in ``store.json``. The change evidence is left out: it was
    traced from where the session was, so it says nothing of what is gone where the session is."""
    from lidarslam.height_check import submap_poses
    params = {**DEFAULTS, **(params or {})}
    sessions, session_id = _latest(store)
    seen = [entry['id'] for entry in store.sessions]
    target = len(sessions) - 1
    directories = [str(store.session_dir(entry['id'])) for entry in sessions]
    transforms = [np.asarray(entry.get('store_from_session', np.eye(4)), dtype=float)
                  for entry in sessions]
    earlier, extra = store._session_args(sessions[:-1])
    before = _core.store_points(earlier, **extra)

    laid = StructureMap(before, target)

    @lru_cache(maxsize=None)
    def spread() -> float:
        return map_spread(before, target, ASSESS)

    def offsets(poses: np.ndarray) -> Offsets:
        own = _core.store_points([directories[-1]], transforms=[transforms[-1]],
                                 optimized_poses=[list(poses)])
        own['session'] = np.full(len(own['state']), target)
        return laid.offsets(own, ASSESS['cell_m'])

    start = poses = submap_poses(directories, transforms)[-1]
    fit = offsets(poses)
    result: dict[str, Any] = {'session': session_id, 'off': is_off(fit, spread), 'repaired': False,
                              'rounds': []}
    if not result['off']:
        return result
    aligner = _Aligner(directories, transforms, target, params)
    trial = poses
    for number in range(1, params['rounds'] + 1):
        trial, used = aligner.round(trial)
        if not used:
            result['rounds'].append({'registrations': 0, 'taken': False})
            break
        trial = _level(trial, start)
        trial_fit = offsets(trial)
        taken = is_better(fit, trial_fit, params)
        result['rounds'].append({'registrations': used, 'taken': taken})
        if log is not None:
            log(f"round {number}: {used} registrations, {'taken' if taken else 'refused'}")
        if taken:
            poses, fit = trial, trial_fit
    if poses is start:
        return result
    moved = np.linalg.norm(poses[:, :2, 3] - start[:, :2, 3], axis=1)
    summary = {'repaired_from': session_id, 'median_moved_m': round(float(np.median(moved)), 3),
               'max_moved_m': round(float(moved.max()), 3), 'still_off': is_off(fit, spread)}
    new_id = _write(store, sessions[-1], poses, summary, seen)
    result.update(repaired=True, new_session=new_id, **summary)
    return result


def _write(store: Any, entry: dict[str, Any], poses: np.ndarray, summary: dict[str, Any],
           seen: list[str]) -> str:
    """A copy of session ``entry`` at ``poses``, committed in its place."""
    source = store.session_dir(entry['id'])
    session_id, directory = store.new_session()
    try:
        for path in sorted(source.iterdir()):
            if path.is_file() and path.name not in (EVIDENCE_FILE, POSES_FILE, 'session.json'):
                shutil.copy2(path, directory / path.name)
        np.save(directory / POSES_FILE, poses, allow_pickle=False)
        info = {key: value for key, value in entry.items()
                if key not in ('id', 'committed', 'map_change_refined_visibility')}
        info.update(map_change_evidence=False, repair=summary)
        store.replace_latest(session_id, info, seen)
    except BaseException:
        shutil.rmtree(directory)
        raise
    return session_id
