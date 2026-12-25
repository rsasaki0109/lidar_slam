"""Causal observations and append-only removal decisions for a map store."""

from collections import deque
import io
from pathlib import Path
import shutil

import numpy as np

from lidarslam import _core
from lidarslam.disk_writer import DiskWriter
from lidarslam.relocalization import pose_matrix

EVIDENCE_FILE = 'map_change_evidence.npz'
PENDING_LIMIT = 600
# Of a session that keeps a place once, the scans taken in the same square of this size, facing the
# same way (four headings), are traced only for the latest passes.
SCAN_CELL_M = 2.0
SCANS_PER_CELL = 4


class RecentScans:
    """The latest scans of every place, on disk: what a long session holds for tracing grows with
    the site and not with the time driven. They are written and deleted on another thread."""

    def __init__(self, directory):
        self.directory = Path(directory)
        shutil.rmtree(self.directory, ignore_errors=True)
        self.directory.mkdir(parents=True)
        self._cells = {}
        self._count = 0
        self._writer = DiskWriter()

    def add(self, world_from_base, endpoints):
        position = np.floor(world_from_base[:3, 3] / SCAN_CELL_M).astype(int)
        yaw = np.arctan2(world_from_base[1, 0], world_from_base[0, 0])
        cell = self._cells.setdefault((*position.tolist(), int(np.round(yaw / (np.pi / 2))) % 4),
                                      deque())
        path = self.directory / f'{self._count}.npy'
        self._writer.post(self._save, path, np.array(endpoints, dtype='f4'))
        cell.append((self._count, world_from_base, path))
        self._count += 1
        if len(cell) > SCANS_PER_CELL:
            self._writer.post(cell.popleft()[2].unlink)

    @staticmethod
    def _save(path, endpoints):
        # numpy closes a file it wrote to while it holds the interpreter's lock, and closing can
        # wait for the disk as well.
        data = io.BytesIO()
        np.save(data, endpoints, allow_pickle=False)
        path.write_bytes(data.getbuffer())

    def flush(self):
        """Waits until the files are those of the kept scans."""
        self._writer.flush()

    def take(self):
        """The kept scans in the order they were taken (how many came before each, its pose and
        its end points), each read when its turn comes."""
        self.flush()
        kept = sorted((scan for cell in self._cells.values() for scan in cell),
                      key=lambda scan: scan[0])
        self._cells = {}
        for index, world_from_base, path in kept:
            yield index, world_from_base, np.load(path, allow_pickle=False).astype(float)

    def close(self):
        self._cells = {}
        try:
            self.flush()
        finally:
            shutil.rmtree(self.directory, ignore_errors=True)


def _rays(world_from_lidar, endpoints):
    """Where the sensor was, and the end points, in the world frame."""
    world = endpoints @ world_from_lidar[:3, :3].T + world_from_lidar[:3, 3]
    return world_from_lidar[:3, 3], np.ascontiguousarray(world, dtype='f4')


class FirstSessionScans:
    """What moved during the session that starts a store: there is no map to compare with, only
    the session's own latest scans of each place."""

    def __init__(self, extrinsic, directory):
        self.extrinsic = extrinsic
        self.recent = RecentScans(directory)
        self.stamps, self.poses = [], []

    def observe(self, pose, scan):
        """Keeps the scans that start a submap."""
        if pose is not None and pose['new_submap']:
            self.stamps.append(pose['stamp_sec'])
            self.poses.append(pose_matrix(pose['map']))
            self.recent.add(self.poses[-1], np.asarray(scan).reshape(-1, 3))

    def trace(self, directory, placed, move):
        """The voxels (N x 4: submap, x, y, z) of the session written in ``directory``, with its
        submaps at ``placed``, that something moving left. ``move(stamps, poses)`` moves the live
        poses to where the finished session has them: a loop closure can move the whole map."""
        if not self.stamps:
            self.close()
            return np.zeros((0, 4), dtype=np.int32)
        own = _core.SpilledMapChangeEvidence([str(directory)], [list(placed)],
                                             str(self.recent.directory) + '.own')
        poses = move(np.array(self.stamps), np.array(self.poses))
        for index, _, endpoints in self.recent.take():
            own.observe(*_rays(poses[index] @ self.extrinsic, endpoints))
        self.close()
        return own.passed_rows()[:, 1:5]

    def close(self):
        """Removes the scans kept on disk."""
        self.recent.close()


class MapChanges:
    """Accumulate old-map visibility after the session has a verified store pose."""

    def __init__(self, directories, poses, extrinsic, filter_new_points=False,
                 refine_visibility=False, recent_dir=None):
        self.references = [Path(directory).name for directory in directories]
        # The stored sessions are loaded once the session is anchored (the first scan traced),
        # after the relocalizer has let go of its own copy of the store.
        self._sources = (list(directories), poses)
        self._evidence = None
        self.refined_visibility = refine_visibility
        self.extrinsic = extrinsic
        # Scans wait here until the session is anchored. A search that keeps running
        # (relocalize_anywhere) keeps only the latest ones: earlier submaps then have no
        # change evidence.
        self.pending = deque(maxlen=PENDING_LIMIT)
        self.new_evidence = None
        if refine_visibility:
            self.new_evidence = _core.RefinedNewPointEvidence()
        elif filter_new_points:
            self.new_evidence = _core.NewPointEvidence()
        self.next_sample = -float('inf')
        self.capture_poses = {}
        self.suppressed_new_voxels = None
        # With ``defer``, anchored scans are kept and traced only by :meth:`trace`, once the
        # session's placement in the store is final (after the height corrections of `live`).
        self.defer = False
        self.deferred = []
        # ``recent_dir``: for a session that keeps a place once (``drop_covered``, ``drop_stored``).
        # The deferred scans are kept there, only the latest of each place, and only the
        # decisions that change the map are saved.
        self.recent = RecentScans(recent_dir) if recent_dir is not None else None
        if self.recent is not None and self.new_evidence is not None:
            raise ValueError('new points cannot be filtered in a session that drops submaps')

    def observe(self, pose, scan, startup):
        """Queue early scans and trace them once the session joins the store."""
        if pose is not None and (startup.active or startup.transform is not None):
            stamp = pose['stamp_sec']
            sample = self.new_evidence is not None and stamp + .001 >= self.next_sample
            if sample:
                self.next_sample = stamp + .5
            submap = pose['submaps'] - 1 if pose['new_submap'] else None
            if submap is not None or sample:
                endpoints = np.asarray(scan).reshape(-1, 3).copy()
                owner = max(pose['submaps'] - 1, 0)
                self.pending.append((pose_matrix(pose['map']), submap, sample, owner, endpoints))
        if startup.transform is None:
            if not startup.active:
                self.pending.clear()
            return
        if self.pending:
            startup.release_unless_tracking()
        for local_from_base, submap, sample, owner, endpoints in self.pending:
            world_from_base = startup.transform @ local_from_base
            if self.recent is not None:
                self.recent.add(world_from_base, endpoints)
            elif self.defer:
                self.deferred.append((world_from_base, submap, sample, owner, endpoints))
            else:
                self._trace(world_from_base, submap, sample, endpoints)
        self.pending.clear()

    def trace(self, corrections=None):
        """Traces the deferred scans. ``corrections[k]`` (4 x 4, store frame) moves the scans
        taken while submap ``k`` was the newest from where the anchor placed them to where the
        session is committed; without it they are traced where the anchor placed them."""
        deferred, self.deferred = self.deferred, []
        for world_from_base, submap, sample, owner, endpoints in deferred:
            if corrections is not None:
                world_from_base = corrections[min(owner, len(corrections) - 1)] @ world_from_base
            self._trace(world_from_base, submap, sample, endpoints)

    def trace_recent(self, anchored, placed, directory=None):
        """Traces the kept scans, each moved as the stored submap nearest to it was moved from
        where the anchor placed it (``anchored``, N x 4 x 4) to where it is committed. With the
        ``directory`` of the written session it returns the voxels of its own submaps (N x 4:
        submap, x, y, z) that something moving left: these scans looked through them."""
        corrections = placed @ np.linalg.inv(anchored)
        own = None
        if directory is not None:
            own = _core.SpilledMapChangeEvidence([str(directory)], [list(placed)],
                                                 str(self.recent.directory) + '.own')
        for _, world_from_base, endpoints in self.recent.take():
            distance = np.linalg.norm(anchored[:, :3, 3] - world_from_base[:3, 3], axis=1)
            world_from_base = corrections[np.argmin(distance)] @ world_from_base
            self._trace(world_from_base, 0, False, endpoints)
            if own is not None:
                own.observe(*_rays(world_from_base @ self.extrinsic, endpoints))
        self.recent.close()
        return own.passed_rows()[:, 1:5] if own is not None else None

    def close(self):
        """Removes the scans kept on disk."""
        if self.recent is not None:
            self.recent.close()

    def _trace(self, world_from_base, submap, sample, endpoints):
        if submap is not None and self.new_evidence is not None:
            self.capture_poses[submap] = world_from_base
        origin, world = _rays(world_from_base @ self.extrinsic, endpoints)
        if submap is not None:
            self.evidence.observe(origin, world)
        if sample and self.new_evidence is not None:
            self.new_evidence.observe(origin, world)

    @property
    def evidence(self):
        if self._evidence is None:
            if self.recent is not None:
                # Only the decisions are needed: the stored voxels stay on disk.
                self._evidence = _core.SpilledMapChangeEvidence(
                    *self._sources, str(self.recent.directory) + '.voxels')
            else:
                self._evidence = _core.MapChangeEvidence(*self._sources)
            self._sources = None
        return self._evidence

    def rows(self):
        """Return evidence rows in deterministic session, submap and local voxel order."""
        return self.evidence.rows()

    def changed_rows(self, directory, placed, masks, references):
        """The rows that change the removal ``masks`` (those at ``references`` are of the reference
        sessions), given the surfaces of the written session in ``directory`` with its submaps at
        ``placed``. The kept scans are used up."""
        evidence, self._evidence = self.evidence, None
        return evidence.changed_rows(str(directory), list(placed), masks, references)

    def write(self, directory, rows):
        """Save the scan evidence and decisions in the updating session's directory."""
        extra = {}
        if self.new_evidence is not None:
            mask = self.new_evidence.suppression_mask(
                directory, self.capture_poses, self.extrinsic[:3, 3])
            extra['new_rows'] = np.asarray(sorted(mask), dtype=np.int64).reshape(-1, 4)
            self.suppressed_new_voxels = len(mask)
        np.savez_compressed(Path(directory) / EVIDENCE_FILE, references=self.references,
                            rows=rows, **extra)


def decide(masks, references, rows):
    """Applies the decisions of ``rows`` to the masks (``_core.RemovedVoxels``) of the sessions
    ``references`` (indices), some at a time: each takes a copy."""
    for first in range(0, len(rows), 200000):
        masks.decide(references, rows[first:first + 200000])


def _blocks(archive, name, size=200000):
    """The array ``name`` of an open npz archive, at most ``size`` rows at a time: the evidence of a
    long session is hundreds of MB when it is read whole."""
    with archive.zip.open(f'{name}.npy') as member:
        version = np.lib.format.read_magic(member)
        read_header = {(1, 0): np.lib.format.read_array_header_1_0,
                       (2, 0): np.lib.format.read_array_header_2_0}.get(version)
        shape, fortran, dtype = read_header(member) if read_header else ((), True, None)
        if len(shape) == 2 and not fortran and not dtype.hasobject and shape[1]:
            stride = dtype.itemsize * shape[1]
            for first in range(0, max(shape[0], 1), size):
                data = member.read(min(size, shape[0] - first) * stride)
                yield np.frombuffer(data, dtype=dtype).reshape(-1, shape[1])
            return
    yield archive[name]


def removal_masks(store, sessions):
    """Replay committed decisions in session order into per-submap removal masks
    (``_core.RemovedVoxels``)."""
    index = {entry['id']: i for i, entry in enumerate(sessions)}
    masks = _core.RemovedVoxels(len(sessions))
    for i, entry in enumerate(sessions):
        if not entry.get('map_change_evidence'):
            continue
        path = store.session_dir(entry['id']) / EVIDENCE_FILE
        with np.load(path, allow_pickle=False) as evidence:
            references = [index[name] for name in evidence['references'].tolist()]
            if any(ref >= i for ref in references):
                raise ValueError(f'{path}: evidence must refer to earlier committed sessions')
            if 'new_rows' in evidence:
                for new_rows in _blocks(evidence, 'new_rows'):
                    if (new_rows.ndim != 2 or new_rows.shape[1] != 4 or
                            new_rows.dtype.kind != 'i' or
                            np.any((new_rows[:, 0] < 0) | (new_rows[:, 0] >= entry['submaps']))):
                        raise ValueError(f'{path}: invalid new-point suppression mask')
                    masks.suppress(i, new_rows)
            counts = np.array([sessions[ref]['submaps'] for ref in references], dtype=np.int64)
            for rows in _blocks(evidence, 'rows'):
                if (rows.ndim != 2 or rows.shape[1] != 9 or rows.dtype.kind != 'i' or
                        np.any((rows[:, 0] < 0) | (rows[:, 0] >= len(references))) or
                        np.any((rows[:, 8] < 0) | (rows[:, 8] > 2))):
                    raise ValueError(f'{path}: invalid change evidence rows')
                rows = rows[rows[:, 8] != 0]
                if np.any((rows[:, 1] < 0) | (rows[:, 1] >= counts[rows[:, 0]])):
                    raise ValueError(f'{path}: evidence refers to a missing submap')
                decide(masks, references, rows)
    return masks
