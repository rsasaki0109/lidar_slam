"""Leave out of a new session what the stored sessions already show.

A robot that drives the same site every day would add a lap to the store per day. With
``Session(drop_stored=True)`` a written session is compared with the sessions committed before it,
where it was located, corrected and checked, and only its submaps that show something new stay
(docs/roadmap/edge-lifelong-2026-12.md). The comparison is that of ``drop_covered_submaps``
(``submap_coverage.hpp``), against the points the map holds: what change evidence or an edit
removed covers nothing.
"""

from __future__ import annotations

import os
from pathlib import Path
from typing import Any
import zipfile

import numpy as np

from lidarslam import _core
from lidarslam.relocalization import tracked_poses

DRIVEN_POSES_FILE = 'driven_submap_poses.npy'


def aligned_sessions(store) -> list[dict[str, Any]]:
    """The entries of the sessions in the store frame."""
    aligned = {path for path, _ in store._aligned_sessions()}
    return [entry for entry in store.sessions if str(store.session_dir(entry['id'])) in aligned]


def coverage(store, directory: str | Path, transform,
             params: dict[str, Any] | None = None,
             removed: list[dict] | None = None) -> np.ndarray:
    """One row per submap of the written session in ``directory`` (store transform
    ``transform``): cells, cells the store does not cover, the largest group of those, and
    whether the submap shows nothing new. ``removed``: the removal masks of the sessions in the
    store frame, when they are not those of the store (the session's own evidence counts too)."""
    sessions = aligned_sessions(store)
    if not sessions:
        return np.zeros((0, 4), dtype=np.int64)
    dirs, extra = store._session_args(sessions)
    if removed is not None:
        extra['removed'] = removed
    return _core.store_coverage(dirs, str(directory), np.asarray(transform, dtype=float),
                                tracked_poses(directory), params=params or {}, **extra)


def keep(directory: str | Path, kept: list[int], transform) -> None:
    """Rewrites a written, not yet committed session with only the submaps at the ascending
    indices ``kept``: submaps.bin, its keyframe windows and its tracked poses. For a session with
    tracked poses, where every driven submap was before and after that correction is kept for
    :meth:`lidarslam.store.Store.committed_trajectory`."""
    directory = Path(directory)
    tracked = tracked_poses(directory)
    if len(tracked):
        placed = np.array(_core.store_submap_poses(
            [str(directory)], [np.asarray(transform, dtype=float)])[0], dtype=float)
        np.save(directory / DRIVEN_POSES_FILE, np.stack([placed.reshape(-1, 4, 4), tracked]),
                allow_pickle=False)
    _core.keep_stored_submaps(str(directory), kept)
    if len(tracked):
        np.save(directory / 'store_submap_poses.npy', tracked[kept], allow_pickle=False)
    windows = directory / 'keyframe_windows.npz'
    if windows.is_file():
        renumbered = directory / 'keyframe_windows.npz.tmp'
        with zipfile.ZipFile(windows) as source, zipfile.ZipFile(
                renumbered, mode='w', compression=zipfile.ZIP_DEFLATED) as target:
            names = set(source.namelist())
            for new, old in enumerate(kept):
                if f'{old}.npy' in names:
                    target.writestr(f'{new}.npy', source.read(f'{old}.npy'))
        os.replace(renumbered, windows)
