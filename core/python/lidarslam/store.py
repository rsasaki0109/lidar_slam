"""A long-term map store: the mapping sessions of one place, the Autoware map bundle an export.

docs/roadmap/long-term-mapping-2026-11.md (milestone L2). A store is a directory::

    store.json        format, version, frame and the committed sessions, in order
    sessions/<id>/    one session: submaps.bin (the backend's submaps: stamps, odometry and
                      optimized poses, compressed scans), pose_graph.g2o, the parameters it was
                      mapped with (odometry_params.json, backend_params.json), session.json
    export/           the Autoware map bundle exported from the committed sessions

Sessions are append-only. A session's directory is written first; the session is part of the
map only once ``store.json`` lists it, and ``store.json`` is replaced in one rename, so a crash
leaves either the old or the new list. :meth:`Store.rollback` takes the latest session off the
list and leaves every file as it was. The bundle in ``export/`` is rebuilt from the committed
sessions (:meth:`Store.export`); for a store of one session it is, byte for byte, the bundle the
backend wrote for that session.

A live session (:class:`lidarslam.live.Session` with ``store=``) adds itself when it finishes.
Sessions anchored to the primary map record ``store_from_session``. A session that never
anchored keeps its own frame: it stays committed, but the map (:attr:`Store.map_sessions`: the
export, the points and what is built from them) leaves it out.
When present, ``store_submap_poses.npy`` holds the session's absolute tracked submap poses in
``submaps.bin`` order, which take precedence over the rigid transform for export.
A session added with ``drop_stored`` holds only the submaps that showed something new (its
``driven_submaps`` says how many there were); its pose_graph.g2o is still that of the whole drive.

Reviewed edits (:mod:`lidarslam.map_edits`, by a person or an agent) are ``edits/<id>.json``,
listed in ``store.json`` under ``edits`` in the order they apply. The export applies them after
the change evidence; :meth:`Store.rollback_edit` takes the latest one off the list.

Several sessions (robots) can use one store at the same time. Each localizes in, and compares
its heights and changes with, the sessions committed when it opened the store. Every change of
``store.json`` (commit, rollback, edits) holds a lock (``store.lock``, POSIX ``flock``) and reads
the list again first, so a commit never drops one made since; a session committed while another
was running is recorded in the later one's entry as ``concurrent_with``. An export is built from
the list as it was when it started and replaces ``export/`` only if the list is still the same.
"""

from __future__ import annotations

from contextlib import contextmanager
from datetime import datetime, timezone
import json
import os
from pathlib import Path
import shutil
import sys
from typing import Any, Callable

import numpy as np

from lidarslam import _core

try:
    import fcntl
except ImportError:  # no flock (Windows): one writer at a time is up to the caller
    fcntl = None

class SessionRefused(Exception):
    """A written session that a check kept out of the map (it stays uncommitted)."""


class NothingNew(Exception):
    """A written session that shows nothing the stored sessions do not (its files are removed)."""


FORMAT = 'lidarslam-map-store'
VERSION = 1
_INDEX = 'store.json'
_LOCK = 'store.lock'


def _write_json(path: Path, value: Any) -> None:
    """Writes path through a temporary file and one rename."""
    temporary = path.with_name(path.name + '.tmp')
    with temporary.open('w', encoding='utf-8') as handle:
        json.dump(value, handle, indent=2, sort_keys=False)
        handle.write('\n')
        handle.flush()
        os.fsync(handle.fileno())
    os.replace(temporary, path)


def _jsonable(params: dict[str, Any]) -> dict[str, Any]:
    out = {}
    for key, value in params.items():
        if isinstance(value, bytes):
            raise TypeError(f'parameter {key!r}: a bytes value cannot be stored')
        out[key] = list(value) if isinstance(value, tuple) else value
    return out


class Store:
    """A map store directory; :meth:`create` a new one or :meth:`open` an existing one."""

    def __init__(self, path: str | Path, index: dict[str, Any]):
        self.path = Path(path)
        self._index = index

    @classmethod
    def create(cls, path: str | Path, frame: str = 'map') -> Store:
        """A new, empty store at path (a missing or empty directory)."""
        path = Path(path)
        if path.exists() and any(path.iterdir()):
            raise FileExistsError(f'{path}: not empty; open it with Store.open')
        (path / 'sessions').mkdir(parents=True, exist_ok=True)
        index = {'format': FORMAT, 'version': VERSION, 'frame': frame, 'sessions': []}
        _write_json(path / _INDEX, index)
        return cls(path, index)

    @staticmethod
    def _read_index(path: Path) -> dict[str, Any]:
        with (path / _INDEX).open(encoding='utf-8') as handle:
            index = json.load(handle)
        if index.get('format') != FORMAT:
            raise ValueError(f'{path}: not a {FORMAT}')
        if index.get('version') != VERSION:
            raise ValueError(f'{path}: store version {index.get("version")} (this reads '
                             f'{VERSION})')
        return index

    @classmethod
    def open(cls, path: str | Path) -> Store:
        path = Path(path)
        return cls(path, cls._read_index(path))

    @contextmanager
    def _locked(self):
        """Holds the store lock and reloads ``store.json``: every read-modify-write of the
        index runs inside, so writers in other processes are never overwritten."""
        with (self.path / _LOCK).open('a') as handle:
            if fcntl is not None:
                fcntl.flock(handle.fileno(), fcntl.LOCK_EX)
            try:
                self._index = self._read_index(self.path)
                yield
            finally:
                if fcntl is not None:
                    fcntl.flock(handle.fileno(), fcntl.LOCK_UN)

    def _state(self) -> tuple[list[str], list[str]]:
        return ([e['id'] for e in self._index['sessions']],
                [e['id'] for e in self._index.get('edits', [])])

    @classmethod
    def open_or_create(cls, path: str | Path, frame: str = 'map') -> Store:
        path = Path(path)
        if (path / _INDEX).exists():
            return cls.open(path)
        return cls.create(path, frame)

    @property
    def frame(self) -> str:
        return self._index['frame']

    @property
    def sessions(self) -> list[dict[str, Any]]:
        """The committed sessions, oldest first (copies of their store.json entries)."""
        return [dict(entry) for entry in self._index['sessions']]

    @property
    def map_sessions(self) -> list[dict[str, Any]]:
        """The committed sessions in the store frame, oldest first: those the map is made of. A
        session that never anchored is not among them."""
        return [dict(entry) for entry in self._in_store_frame(self._index['sessions'])]

    def session_dir(self, session_id: str) -> Path:
        return self.path / 'sessions' / session_id

    def new_session(self) -> tuple[str, Path]:
        """An id and an empty directory for a new session (not yet part of the map)."""
        existing = {p.name for p in (self.path / 'sessions').iterdir()}
        number = len(existing)
        while True:
            session_id = f'{number:04d}'
            directory = self.session_dir(session_id)
            try:
                directory.mkdir()  # atomic: another process may have taken this id
                return session_id, directory
            except FileExistsError:
                number += 1

    def commit(self, session_id: str, info: dict[str, Any] | None = None,
               seen: list[str] | None = None) -> dict[str, Any]:
        """Lists a written session in store.json: from now on it is part of the map. ``seen``
        are the sessions it was mapped against (by default those this handle has read); the
        others committed by then are recorded as ``concurrent_with``."""
        directory = self.session_dir(session_id)
        if not (directory / 'submaps.bin').is_file():
            raise FileNotFoundError(f'{directory}: no submaps.bin')
        seen = set(seen) if seen is not None else {entry['id'] for entry in self._index['sessions']}
        with self._locked():
            if any(entry['id'] == session_id for entry in self._index['sessions']):
                raise ValueError(f'session {session_id} is already committed')
            entry = {'id': session_id,
                     'committed': datetime.now(timezone.utc).isoformat(timespec='seconds')}
            entry.update(info or {})
            concurrent = [e['id'] for e in self._index['sessions'] if e['id'] not in seen]
            if concurrent:
                entry['concurrent_with'] = concurrent
            index = dict(self._index)
            index['sessions'] = [*self._index['sessions'], entry]
            _write_json(self.path / _INDEX, index)
            self._index = index
        return dict(entry)

    def replace_latest(self, session_id: str, info: dict[str, Any], seen: list[str]
                       ) -> dict[str, Any]:
        """Lists the written session ``session_id`` in place of the latest one, in one step, and
        writes its session.json. ``seen`` are the committed sessions it was made from: when others
        were added or taken off since, a ValueError. The files of the one it replaces stay."""
        directory = self.session_dir(session_id)
        if not (directory / 'submaps.bin').is_file():
            raise FileNotFoundError(f'{directory}: no submaps.bin')
        _write_json(directory / 'session.json', {'id': session_id, **info})
        with self._locked():
            if not seen or [e['id'] for e in self._index['sessions']] != seen:
                raise ValueError('the sessions of the store changed in the meantime')
            entry = {'id': session_id,
                     'committed': datetime.now(timezone.utc).isoformat(timespec='seconds'), **info}
            index = dict(self._index)
            index['sessions'] = [*self._index['sessions'][:-1], entry]
            _write_json(self.path / _INDEX, index)
            self._index = index
        return dict(entry)

    def rollback(self) -> dict[str, Any]:
        """Take the latest session off the map and rebuild an evidence-aware export."""
        with self._locked():
            if not self._index['sessions']:
                raise ValueError('the store has no session')
            index = dict(self._index)
            index['sessions'] = self._index['sessions'][:-1]
            _write_json(self.path / _INDEX, index)
            removed = self._index['sessions'][-1]
            rebuild = (any(e.get('map_change_evidence') for e in self._index['sessions'])
                       or bool(self._index.get('edits')))
            self._index = index
        if rebuild and index['sessions']:
            self.export()
        return dict(removed)

    @property
    def edits(self) -> list[dict[str, Any]]:
        """The applied edits, oldest first (copies of their store.json entries)."""
        return [dict(entry) for entry in self._index.get('edits', [])]

    def edit_document(self, edit_id: str) -> dict[str, Any]:
        from lidarslam import map_edits
        return map_edits.read(self.path / 'edits' / f'{edit_id}.json')

    def add_edit(self, edit: dict[str, Any], log: Callable[[str, str], None] | None = None,
                 force: bool = False) -> dict[str, Any]:
        """Writes a reviewed edit (:func:`lidarslam.map_edits.make_edit`), lists it in store.json
        and rebuilds the export. Returns its entry.

        An edit made on a review pack records the store state it saw (``basis``: its sessions
        and edits); it is refused when the store has changed since, unless ``force``."""
        from lidarslam import map_edits
        map_edits.validate(edit)
        with self._locked():
            if not self._index['sessions']:
                raise ValueError('the store has no session to edit')
            basis = edit.get('basis')
            if basis is not None and not force:
                now = {'sessions': [e['id'] for e in self._index['sessions']],
                       'edits': [e['id'] for e in self._index.get('edits', [])]}
                if basis != now:
                    raise ValueError(f'the edit was made on the store as {basis}, it is now '
                                     f'{now}; review a new pack, or force it')
            directory = self.path / 'edits'
            directory.mkdir(exist_ok=True)
            existing = {p.stem for p in directory.glob('*.json')}
            number = len(existing)
            while f'{number:04d}' in existing:
                number += 1
            edit_id = f'{number:04d}'
            document = {**edit, 'id': edit_id,
                        'sessions': [entry['id'] for entry in self._index['sessions']]}
            _write_json(directory / f'{edit_id}.json', document)
            entry = {'id': edit_id, 'author': edit['author'], 'reason': edit['reason'],
                     'operations': len(edit['operations']),
                     'voxels': sum(len(op['voxels']) for op in edit['operations']),
                     'applied': datetime.now(timezone.utc).isoformat(timespec='seconds')}
            index = dict(self._index)
            index['edits'] = [*self._index.get('edits', []), entry]
            _write_json(self.path / _INDEX, index)
            self._index = index
        self.export(log=log)
        return dict(entry)

    def rollback_edit(self, log: Callable[[str, str], None] | None = None) -> dict[str, Any]:
        """Takes the latest edit off the list (its file stays) and rebuilds the export."""
        with self._locked():
            edits = self._index.get('edits', [])
            if not edits:
                raise ValueError('the store has no edit')
            index = dict(self._index)
            index['edits'] = edits[:-1]
            _write_json(self.path / _INDEX, index)
            self._index = index
        if index['sessions']:
            self.export(log=log)
        return dict(edits[-1])

    def _edit_voxels(self) -> dict[str, list[list[int]]]:
        from lidarslam import map_edits
        if not self._index.get('edits'):
            return {}
        remove, keep = map_edits.fold(
            self.edit_document(entry['id']) for entry in self._index['edits'])
        return {'edit_remove': remove.tolist(), 'edit_keep': keep.tolist()}

    def _session_args(self, sessions: list[dict[str, Any]], removed=None
                      ) -> tuple[list[str], dict[str, Any]]:
        """The session directories and the pose, evidence and edit arguments of the export.
        ``removed``: the removal masks, when they are at hand."""
        aligned = self._aligned_sessions()
        dirs = [str(self.session_dir(entry['id'])) for entry in sessions]
        transforms = dict(aligned)
        extra = ({'transforms': [transforms.get(directory, np.eye(4).tolist())
                                 for directory in dirs]}
                 if any('store_from_session' in entry for entry in sessions) else {})
        if any((Path(directory) / 'store_submap_poses.npy').is_file() for directory in dirs):
            from lidarslam.relocalization import tracked_poses
            extra['optimized_poses'] = [tracked_poses(directory) for directory in dirs]
        if removed is not None:
            extra['removed'] = removed
        elif any(entry.get('map_change_evidence') for entry in sessions):
            from lidarslam.map_changes import removal_masks
            extra['removed'] = removal_masks(self, sessions)
        extra.update(self._edit_voxels())
        return dirs, extra

    def points(self) -> dict[str, np.ndarray]:
        """Every stored point of the map at its exported pose (``_core.store_points``): ``xyz``,
        ``voxel`` (the store-frame voxel edits address), ``session`` (its index in
        :attr:`sessions`), ``submap`` and ``state`` (0 kept, 1 removed by change evidence,
        2 removed by an edit, 3 kept by an edit). Sessions outside :attr:`map_sessions` have
        none."""
        numbers, sessions = self._numbered_map_sessions()
        dirs, extra = self._session_args(sessions)
        points = _core.store_points(dirs, **extra)
        points['session'] = numbers[points['session']]
        return points

    def visit_points(self, visit: Callable[[dict[str, Any]], None],
                     max_points: int = 500000) -> None:
        """:meth:`points` in pieces of about ``max_points`` points, without holding them all:
        ``visit`` gets dicts of ``xyz``, ``session`` (one index), ``submap`` and ``state``."""
        numbers, sessions = self._numbered_map_sessions()
        dirs, extra = self._session_args(sessions)
        _core.store_point_chunks(
            dirs, lambda chunk: visit({**chunk, 'session': int(numbers[chunk['session']])}),
            max_points, **extra)

    def _numbered_map_sessions(self) -> tuple[np.ndarray, list[dict[str, Any]]]:
        """The sessions of the map and the index of each in the list of all sessions."""
        sessions = self._index['sessions']
        if not sessions:
            raise ValueError('the store has no session')
        in_map = self._in_store_frame(sessions)
        ids = [entry['id'] for entry in sessions]
        return np.array([ids.index(e['id']) for e in in_map], dtype=np.uint16), in_map

    def _in_store_frame(self, sessions: list[dict[str, Any]]) -> list[dict[str, Any]]:
        aligned = {directory for directory, _ in self._aligned_sessions()}
        return [e for e in sessions if str(self.session_dir(e['id'])) in aligned]

    def backend_params(self, session_id: str) -> dict[str, Any]:
        with (self.session_dir(session_id) / 'backend_params.json').open(encoding='utf-8') as f:
            return json.load(f)

    def _aligned_sessions(self) -> list[tuple[str, list[list[float]]]]:
        """Sessions in the primary map frame. Older stores imply identity for the first session."""
        aligned = []
        for index, entry in enumerate(self._index['sessions']):
            transform = entry.get('store_from_session')
            if transform is None and index == 0:
                transform = np.eye(4).tolist()
            if transform is not None:
                aligned.append((str(self.session_dir(entry['id'])), transform))
        return aligned

    def export(self, out_dir: str | Path | None = None,
               params: dict[str, Any] | None = None, stack_sessions: bool = False,
               log: Callable[[str, str], None] | None = None,
               before: str | None = None, layer: str = 'live') -> Path:
        """Writes the Autoware map bundle of the committed sessions; returns its directory.

        ``out_dir`` defaults to ``export/`` in the store, which is replaced only once the new
        bundle is complete. ``params`` are the map-saving parameters (``map_leaf_size``, ...);
        by default the first session's backend parameters. Sessions that never anchored are left
        out, with a warning; ``stack_sessions`` exports them too, at their original local poses.
        ``before`` (a session id, with ``out_dir``) exports the map as it was before that
        session: the sessions committed before it and their change evidence (the edits stay
        applied).
        ``layer='persistent'`` (with ``out_dir``) leaves out what most sessions that looked did not
        see (:mod:`lidarslam.persistence`): parked cars, not walls. ``'live'`` is the place as the
        latest session that looked left it.
        """
        if layer not in ('live', 'persistent'):
            raise ValueError(f"layer {layer!r}: 'live' or 'persistent'")
        if layer == 'persistent' and (out_dir is None or before is not None or stack_sessions):
            raise ValueError('the persistent layer needs an output directory, and is of all the '
                             "map's sessions (no before, no stack_sessions)")
        if out_dir is None:
            if before is not None:
                raise ValueError('exporting the map before a session needs an output directory')
            with self._locked():  # build export/ from the latest list
                pass
        sessions = self._index['sessions']
        if before is not None:
            ids = [entry['id'] for entry in sessions]
            if before not in ids:
                raise ValueError(f'no session {before} in the store')
            sessions = sessions[:ids.index(before)]
        if not sessions:
            raise ValueError('the store has no session' if before is None else
                             f'the store has no session before {before}')
        if not stack_sessions:
            in_map = self._in_store_frame(sessions)
            if len(in_map) < len(sessions):
                kept = {entry['id'] for entry in in_map}
                left_out = [entry['id'] for entry in sessions if entry['id'] not in kept]
                message = (f'store: the map leaves out {", ".join(left_out)}: not anchored to '
                           'the store')
                if log is not None:
                    log('WARN', message)
                else:
                    print(f'[WARN] {message}', file=sys.stderr)
            sessions = in_map
        if params is None:
            params = self.backend_params(sessions[0]['id'])
        dirs, extra = self._session_args(sessions)
        if layer == 'persistent':
            from lidarslam.persistence import transient_voxels
            voxels, summary = transient_voxels(self)
            extra['edit_remove'] = extra.get('edit_remove', []) + voxels.tolist()
            if log is not None:
                log('INFO', f'store: persistent layer: {summary["transient"]} of '
                            f'{summary["live_voxels"]} voxels left out, '
                            f'{summary["undecided"]} seen by one session only')
        if out_dir is not None:
            _core.export_store_bundle(dirs, params, str(out_dir), log, **extra)
            return Path(out_dir)
        final = self.path / 'export'
        # Per process, so that exports running at the same time do not share a directory.
        staging = self.path / f'export.tmp.{os.getpid()}'
        if staging.exists():
            shutil.rmtree(staging)
        built = self._state()
        _core.export_store_bundle(dirs, params, str(staging), log, **extra)
        previous = self.path / f'export.old.{os.getpid()}'
        with self._locked():
            if self._state() != built:
                # The list changed while this bundle was built; the export of whoever changed
                # it covers the newer list, so this one is dropped.
                shutil.rmtree(staging)
                return final
            if final.exists():
                os.replace(final, previous)
            os.replace(staging, final)
        if previous.exists():
            shutil.rmtree(previous)
        return final

    def committed_trajectory(self, session_id: str, poses: np.ndarray) -> np.ndarray:
        """``poses`` (N x 4 x 4, the session's own frame) in the store frame as the session was
        committed: its ``store_from_session``, and for each pose the height profile (tracked
        submap poses) of the submap nearest it."""
        from lidarslam.relocalization import tracked_poses
        entry = next((e for e in self._index['sessions'] if e['id'] == session_id), None)
        if entry is None or 'store_from_session' not in entry:
            raise ValueError(f'no session {session_id} in the store frame')
        transform = np.asarray(entry['store_from_session'], dtype=float)
        placed = transform @ np.asarray(poses, dtype=float).reshape(-1, 4, 4)
        directory = str(self.session_dir(session_id))
        tracked = tracked_poses(directory)
        if not len(tracked):
            return placed
        from lidarslam.stored_cover import DRIVEN_POSES_FILE
        driven = Path(directory) / DRIVEN_POSES_FILE

        def submaps(tracked_list):
            relocalizer = _core.StoreRelocalizer([directory], [transform], [{}], [tracked_list])
            return np.array([np.asarray(p) for p in relocalizer.session_poses()[0]]
                            ).reshape(-1, 4, 4)

        # A session stored without the submaps the store already showed was corrected as a whole.
        anchored, committed = (np.load(driven, allow_pickle=False) if driven.is_file()
                               else (submaps([]), submaps(tracked)))
        from scipy.spatial import cKDTree
        _, nearest = cKDTree(anchored[:, :3, 3]).query(placed[:, :3, 3])
        correction = committed @ np.linalg.inv(anchored)
        return correction[nearest] @ placed

    def add_session(self, write: Callable[[str], int], odometry_params: dict[str, Any],
                    backend_params: dict[str, Any], info: dict[str, Any] | None = None,
                    export: bool = True,
                    log: Callable[[str, str], None] | None = None,
                    before_commit: Callable[[str], dict[str, Any] | None] | None = None
                    ) -> dict[str, Any]:
        """Writes a session with ``write(directory)`` (returns its submap count), commits it and,
        when ``export`` is true, exports the bundle. Returns its entry.
        ``before_commit(directory)`` runs on the written session; it may return entries that
        replace those of ``info`` (a corrected ``store_from_session``), or raise
        :class:`SessionRefused`: the session is then left uncommitted, as after a crash. After
        :class:`NothingNew` the written files are removed."""
        session_id, directory = self.new_session()
        submaps = write(str(directory))
        _write_json(directory / 'odometry_params.json', _jsonable(odometry_params))
        _write_json(directory / 'backend_params.json', _jsonable(backend_params))
        entry_info = {'submaps': submaps, **(info or {})}
        _write_json(directory / 'session.json', {'id': session_id, **entry_info})
        if before_commit is not None:
            try:
                updates = before_commit(str(directory))
            except NothingNew:
                shutil.rmtree(directory)
                raise
            if updates:
                entry_info.update(updates)
                _write_json(directory / 'session.json', {'id': session_id, **entry_info})
        entry = self.commit(session_id, entry_info)
        if export:
            self.export(log=log)
        return entry
