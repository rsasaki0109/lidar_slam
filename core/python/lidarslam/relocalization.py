"""Causal startup registration against the primary frame of a long-term store."""

from collections import deque
from concurrent.futures import ThreadPoolExecutor
import os
from pathlib import Path
import shutil
import tempfile
import zipfile
import zlib

import numpy as np
from scipy.spatial.transform import Rotation, Slerp

from lidarslam import _core
from lidarslam.disk_writer import DiskWriter


def pose_matrix(pose):
    """Convert a finite [x, y, z, qx, qy, qz, qw] pose to a rigid transform."""
    values = np.asarray(pose, dtype=np.float64)
    if values.shape != (7,) or not np.isfinite(values).all() or not np.any(values[3:]):
        raise ValueError('expected a finite pose [x, y, z, qx, qy, qz, qw] with nonzero quaternion')
    transform = np.eye(4)
    transform[:3, :3] = Rotation.from_quat(values[3:]).as_matrix()
    transform[:3, 3] = values[:3]
    return transform


WINDOW_STEP_M = 0.05  # of a compact window; registration averages the points of 0.25 m voxels


def _offsets(count, axis):
    """A shift in [-0.5, 0.5) steps per point of an axis, spread evenly. The points are shifted by
    it before they are rounded and back after: a floor or wall then keeps its place on average,
    where plain rounding moves all of its points the same way."""
    turns = np.arange(1, count + 1) * (.8191725134, .6710436067, .5497004779)[axis]
    turns %= 1.
    turns -= .5
    return turns


def pack_window(points):
    """The points (N x 3, float32) as a compressed byte array: rounded to WINDOW_STEP_M
    (:func:`_offsets`), each as its difference from the one before (neighbours, in the order the
    thinning gives). The points as they are when one is out of reach."""
    shifts = np.stack([_offsets(len(points), axis) for axis in range(3)], axis=1)
    steps = np.round(np.asarray(points) / WINDOW_STEP_M + shifts)
    if not len(steps) or not np.abs(steps).max() < 2 ** 15:
        return points
    # Differences wrap around in 16 bits, and so does the sum that undoes them.
    steps = np.diff(steps.astype('<i2'), axis=0, prepend=np.zeros((1, 3), '<i2'))
    data = np.ascontiguousarray(steps.T).view(np.uint8).reshape(3, -1, 2).transpose(0, 2, 1)
    packer = zlib.compressobj(1, zlib.DEFLATED, zlib.MAX_WBITS, 9, zlib.Z_RLE)
    header = b'\x01' + np.array([WINDOW_STEP_M], '<f8').tobytes()
    return np.frombuffer(header + packer.compress(data.tobytes()) + packer.flush(), dtype=np.uint8)


def unpack_window(stored):
    """The points of a stored window, compact (:func:`pack_window`) or not."""
    if stored.dtype != np.uint8:
        return stored
    data = stored.tobytes()
    first = data[0] == 0x78  # the first version: 1.25 mm, without header and shifts
    if not first and data[0] != 1:
        raise ValueError(f'unknown compact window format {data[0]}')
    step = .00125 if first else np.frombuffer(data[1:9], '<f8')[0]
    data = np.frombuffer(zlib.decompress(data[0 if first else 9:]), np.uint8).reshape(3, 2, -1)
    points = np.empty((data.shape[2], 3), dtype='f4')
    for axis in range(3):  # one at a time: less memory at once
        steps = np.ascontiguousarray(data[axis].T).view('<i2')[:, 0]
        steps = np.cumsum(steps, dtype='<i2')
        points[:, axis] = (steps if first else steps - _offsets(len(steps), axis)) * step
    return points


THINNED = b'thinned'  # the comment of an archive that thin_windows has dropped windows from


def _unsearched(data, directory):
    """Empty scans for the submaps that lost their window to :func:`thin_windows`. Without one the
    matcher would search the submap's own cloud instead, and hold it in memory."""
    if data is None or data.zip.comment != THINNED:
        return {}
    from lidarslam.height_check import submap_poses
    count = len(submap_poses([str(directory)], [np.eye(4)])[0])
    return {index: np.empty((0, 3), dtype='f4')
            for index in set(range(count)) - {int(name) for name in data.files}}


def thin_windows(aligned_sessions, sessions, radius=1.5):
    """Leaves each place the windows of the latest ``sessions`` stored sessions that have one within
    ``radius`` of it (3-D, submap positions; the windows of one session do not count for each
    other) and drops the older ones: later sessions are not searched for there. The submaps, and so
    the map, stay. Returns how many were dropped."""
    from scipy.spatial import cKDTree
    from lidarslam.height_check import submap_poses
    later, dropped = [], 0
    for directory, transform in reversed(list(aligned_sessions)):
        path = Path(directory) / 'keyframe_windows.npz'
        if not path.is_file():
            continue
        with zipfile.ZipFile(path) as archive:
            indices = sorted(int(Path(name).stem) for name in archive.namelist())
        if not indices:
            continue
        positions = submap_poses([str(directory)], [transform])[0][indices, :3, 3]
        count = np.zeros(len(indices), dtype=int)
        for tree in later:
            count += tree.query(positions)[0] <= radius
        stay = count < sessions
        if stay.any():
            later.append(cKDTree(positions[stay]))
        if stay.all():
            continue
        thinned = path.with_suffix('.npz.tmp')
        kept = {index: index for index, keep in zip(indices, stay) if keep}
        renumber_windows(path, thinned, kept)
        with zipfile.ZipFile(thinned, 'a') as archive:
            archive.comment = THINNED
        os.replace(thinned, path)
        dropped += len(indices) - len(kept)
    return dropped


def renumber_windows(source, target, kept):
    """Writes the windows of the archive ``source`` that ``kept`` names to the file ``target``,
    numbered by their place in it (or, for a dict, by its keys). They are copied as they are, not
    compressed again."""
    numbered = kept.items() if isinstance(kept, dict) else enumerate(kept)
    with zipfile.ZipFile(source) as archive, zipfile.ZipFile(target, mode='w') as renumbered:
        members = {member.filename: member for member in archive.infolist()}
        for new, old in numbered:
            member = members.get(f'{old}.npy')
            if member is None:
                continue
            archive.fp.seek(member.header_offset)
            header = archive.fp.read(zipfile.sizeFileHeader)
            # The name and the extra field stand between the header and the data.
            archive.fp.seek(int.from_bytes(header[26:28], 'little') +
                            int.from_bytes(header[28:30], 'little'), 1)
            data = archive.fp.read(member.compress_size)
            copy = zipfile.ZipInfo(f'{new}.npy', member.date_time)
            for name in ('compress_type', 'CRC', 'compress_size', 'file_size', 'external_attr'):
                setattr(copy, name, getattr(member, name))
            renumbered.fp.seek(renumbered.start_dir)
            copy.header_offset = renumbered.fp.tell()
            renumbered.fp.write(copy.FileHeader(zip64=False) + data)
            renumbered.start_dir = renumbered.fp.tell()
            renumbered.filelist.append(copy)
            renumbered.NameToInfo[copy.filename] = copy
            renumbered._didModify = True


class _Scratch:
    """Arrays of N x 3 points that are used again: a new one for every scan is memory the system
    has to clear each time, or that malloc keeps."""

    def __init__(self, dtype='f8'):
        self._dtype = dtype
        self._free = []

    def take(self, count):
        """``count`` points of any value, in an array of its own until it is given back."""
        array = self._free.pop() if self._free else np.empty((0, 3), self._dtype)
        if len(array) < count:
            array = np.empty((count + count // 8, 3), self._dtype)
        return array[:count]

    def give(self, points):
        """Takes back what :meth:`take` returned; nobody may look at it any more."""
        self._free.append(points.base)


def _moved(points, rotation, offset, out):
    """points @ rotation.T + offset in ``out`` (float64, another array than ``points``)."""
    np.matmul(points, rotation.T, out=out)
    out += offset
    return out


class KeyframeWindows:
    """Collect the deskewed scans around each committed backend keyframe. ``compact``: keep them
    rounded to a few centimetres (:func:`pack_window`), in less space and time."""

    def __init__(self, lidar_extrinsic, out_dir, compact=False):
        self.compact = compact
        self.extrinsic = pose_matrix(lidar_extrinsic)
        self.samples = deque()
        self.pending = deque()
        self._scratch, self._scratch_f4 = _Scratch(), _Scratch('f4')
        self._writer = DiskWriter()  # the only one that touches the archive until `write`
        self._spool = tempfile.TemporaryFile(dir=out_dir)
        self._archive = zipfile.ZipFile(self._spool, mode='w', compression=(
            zipfile.ZIP_STORED if compact else zipfile.ZIP_DEFLATED))

    def add_scan(self, output):
        points = np.asarray(output['deskewed_scan']).reshape(-1, 3)
        pose = pose_matrix(output['pose'])
        body = _moved(points, self.extrinsic[:3, :3], self.extrinsic[:3, 3],
                      self._scratch.take(len(points)))
        self.samples.append((output['time_ns'] * 1e-9, _moved(
            body, pose[:3, :3], pose[:3, 3], self._scratch.take(len(points)))))
        self._scratch.give(body)

    def add_keyframe(self, pose):
        odometry = pose_matrix(pose['odometry'])
        frame = odometry.copy()
        yaw = np.arctan2(odometry[1, 0], odometry[0, 0])
        frame[:3, :3] = Rotation.from_rotvec([0, 0, yaw]).as_matrix()
        self.pending.append((pose['submaps'] - 1, pose['stamp_sec'], frame,
                             odometry, pose_matrix(pose['map'])))

    def advance(self, stamp):
        while self.pending and stamp > self.pending[0][1] + 1:
            index, key_time, frame, odometry, local_map = self.pending.popleft()
            scans = [cloud for t, cloud in self.samples if abs(t - key_time) <= 1]
            if not scans:
                continue
            base_from_frame = np.linalg.inv(odometry) @ frame
            points, local = self._window(scans, frame, base_from_frame)
            thinned = _core.StoreRelocalizer.thin(local)
            self._scratch_f4.give(local)
            self._writer.post(self._save, index, thinned)
            yield index, frame, odometry, local_map, points, thinned
        keep_after = (self.pending[0][1] if self.pending else stamp) - 1
        while self.samples and self.samples[0][0] < keep_after:
            self._scratch.give(self.samples.popleft()[1])

    def _window(self, scans, frame, base_from_frame):
        """The points of the scans within 40 m of the keyframe as float32, in its level frame and
        (scratch) in the body's. One scan after the other: all of them at once are several arrays
        of some MB, for every keyframe."""
        most = sum(map(len, scans))
        points, local = np.empty((most, 3), 'f4'), self._scratch_f4.take(most)
        count = 0
        for scan in scans:
            first, second = (self._scratch.take(len(scan)) for _ in range(2))
            np.subtract(scan, frame[:3, 3], out=first)
            cloud = np.matmul(first, frame[:3, :3], out=second)
            near = np.sqrt(np.square(cloud, out=first).sum(axis=1)) < 40
            end = count + np.count_nonzero(near)
            np.compress(near, cloud, axis=0, out=first[:end - count])
            points[count:end] = first[:end - count]
            first[:end - count] = points[count:end]  # what float32 kept of them
            local[count:end] = _moved(first[:end - count], base_from_frame[:3, :3],
                                      base_from_frame[:3, 3], second[:end - count])
            self._scratch.give(first)
            self._scratch.give(second)
            count = end
        return points[:count], local[:count]

    def _save(self, index, thinned):
        with self._archive.open(f'{index}.npy', 'w') as handle:
            np.lib.format.write_array(
                handle, pack_window(thinned) if self.compact else thinned, allow_pickle=False)

    def write(self, directory, kept=None):
        """Writes the windows to a stored session. ``kept``: the keyframe each of its submaps is,
        when the session does not hold every keyframe."""
        try:
            self.flush()
            self._archive.close()
            self._spool.seek(0)
            with (Path(directory) / 'keyframe_windows.npz').open('wb') as handle:
                if not kept:
                    shutil.copyfileobj(self._spool, handle)
                else:
                    renumber_windows(self._spool, handle, kept)
        finally:
            self._spool.close()

    def flush(self):
        """Waits until the archive holds every window so far."""
        self._writer.flush()


ANYWHERE_INTERVAL_SEC = 2.0
# After a search that registered candidates and found nothing, the next one waits twice as long
# (up to this, in data time; chosen on the NCLT development store): registering a candidate
# costs seconds, and outside the stored area such searches made a session fall behind real
# time. A found candidate resets the interval.
ANYWHERE_MAX_INTERVAL_SEC = 8.0
# Scan Context distance below which match_anywhere registers a candidate (C++ matchAnywhere).
ANYWHERE_DESCRIPTOR_GATE = 0.18
# When nothing is under the gate, so many of the closest places up to a distance of 0.26 are
# registered with few points: an odometry that started tilted keeps the right place above the gate.
ANYWHERE_BEYOND_GATE = 1


def _agrees(a, b, meters, degrees):
    """Two rigid transforms within a distance and a yaw difference."""
    yaw = np.arctan2(a[1, 0], a[0, 0]) - np.arctan2(b[1, 0], b[0, 0])
    return (np.linalg.norm(a[:3, 3] - b[:3, 3]) <= meters and
            abs(np.arctan2(np.sin(yaw), np.cos(yaw))) <= np.deg2rad(degrees))


def tracked_poses(directory):
    """Read optional absolute keyframe poses of a stored session."""
    path = Path(directory) / 'store_submap_poses.npy'
    return np.load(path, allow_pickle=False) if path.is_file() else []


class StartupRelocalization:
    """Verify an initial pose and optionally track it with fixed-reference loop factors."""

    def __init__(self, aligned_sessions, initial_pose, track=False, shared_surfaces=False,
                 anywhere=False, background=False, waiting=False):
        # ``waiting``: no pose is known yet; nothing is searched, and the search does not
        # expire, until set_prior gives one.
        self.waiting = waiting
        self._latest = None
        self.prior = pose_matrix(initial_pose) if initial_pose is not None else None
        if anywhere and initial_pose is not None:
            raise ValueError('choose either an initial pose or a search anywhere')
        # Search every stored keyframe for as long as the session runs; accept only when two
        # keyframes give the same session transform.
        self.anywhere = anywhere
        self._candidate = None
        self._last_search = -np.inf
        self._search_interval = ANYWHERE_INTERVAL_SEC
        # With ``background`` an anywhere-search runs on a worker thread and its result is used
        # at the first keyframe after it finishes, so a search that registers candidates does
        # not stall tracking (live --realtime). The outcome then depends on wall-clock timing;
        # without it searches run in line and a replay is deterministic.
        self._executor = ThreadPoolExecutor(max_workers=1) if anywhere and background else None
        self._pending = None
        directories, transforms = zip(*aligned_sessions)
        poses = [tracked_poses(path) for path in directories]
        archives = [Path(directory) / 'keyframe_windows.npz' for directory in directories]
        if shared_surfaces:
            windows, unsearched = [], []
            for directory, path in zip(directories, archives):
                if path.is_file():
                    with np.load(path, allow_pickle=False) as data:
                        windows.append({int(index): unpack_window(data[index])
                                        for index in data.files})
                        unsearched.append(_unsearched(data, directory))
                else:
                    windows.append({})
                    unsearched.append({})
            self.matcher = _core.StoreRelocalizer(
                directories, transforms,
                [{**window, **empty} for window, empty in zip(windows, unsearched)], poses)
        else:
            # The stored keyframe windows are read when a keyframe is described or registered,
            # not held: a store of many sessions would otherwise need them all in memory.
            opened = [np.load(path, allow_pickle=False) if path.is_file() else None
                      for path in archives]
            on_demand = [sorted(int(index) for index in data.files) if data is not None else []
                         for data in opened]

            def loader(session, submap):
                return unpack_window(opened[session][str(submap)])

            unsearched = [_unsearched(*pair) for pair in zip(opened, directories)]
            self.matcher = _core.StoreRelocalizer(directories, transforms, unsearched, poses,
                                                  on_demand, loader)
            if anywhere or waiting or initial_pose is not None:
                # Read and describe every stored keyframe before the session starts: the search
                # and the check of a given pose need them all and should not read them then.
                self.matcher.describe_all()
            windows = []
        self._surfaces = None
        if shared_surfaces and sum(bool(window) for window in windows) >= 2:
            from lidarslam.shared_surfaces import SharedSurfaces
            self._surfaces = SharedSurfaces.from_windows(windows, self.matcher.session_poses())
        # Where in the store the last keyframe fits better than at the given pose, which was
        # refused for it (the keyframe's 4 x 4 pose), or None.
        self.better_elsewhere = None
        self.first_stamp = None
        self.expired = False
        self.transform = None
        self.anchor_stamp = None
        self.track = track
        self._odometry = []
        self._observations = []
        self._initial_odometry = None

    def add_keyframe(self, pose):
        if self.track:
            if pose['submaps'] != len(self._odometry) + 1:
                raise RuntimeError('tracking keyframes must arrive in submap order')
            self._odometry.append(pose_matrix(pose['odometry']))

    def receive(self, header):
        if not self.active:
            return
        stamp = header.stamp.sec + header.stamp.nanosec * 1e-9
        if self.first_stamp is None:
            self.first_stamp = stamp
        elif stamp - self.first_stamp > 10 and not self.anywhere and not self.waiting:
            self.expired = True

    def set_prior(self, store_from_odometry):
        """Give (or replace) the start pose: the session's odometry frame in the store, a rigid
        4 x 4 transform within 2 m and 20 degrees. From now on only this pose is verified, and
        it does not expire. The latest keyframe is tried at once, since a robot standing still
        makes no new one. Returns whether the session is anchored."""
        if self.transform is not None:
            raise RuntimeError('the session is already anchored')
        self.close()
        self.anywhere = False
        self.waiting = True
        self.expired = False
        self.better_elsewhere = None
        self.prior = np.asarray(store_from_odometry, dtype=np.float64).reshape(4, 4)
        if self._latest is not None:
            self.observe(*self._latest)
        return self.transform is not None

    def stored_height(self, x, y):
        """The height of the stored submap nearest (x, y) in the store."""
        positions = np.array([np.asarray(pose)[:3, 3] for session in self.matcher.session_poses()
                              for pose in session])
        return float(positions[np.argmin(np.hypot(*(positions[:, :2] - (x, y)).T)), 2])

    def _match(self, frame, odometry, local_map, points):
        if self.active and self.waiting and self.prior is None:
            return
        if self.active:
            prior = self.prior @ frame if self.prior is not None else None
        elif self.track and self.transform is not None:
            prior = self.transform @ local_map @ np.linalg.inv(odometry) @ frame
        else:
            return
        if prior is not None:
            result = self.matcher.match_with_reference(points, prior)
        elif self.anywhere:
            result = self.matcher.match_anywhere(points, ANYWHERE_BEYOND_GATE)
        else:
            result = self.matcher.match_near_launch(points)
        if result is None:
            return
        reference, proposal = result
        if self.transform is None and prior is not None:
            # A place that looks like the robot's fits too; its own fits better.
            self.better_elsewhere = self.matcher.better_elsewhere(points, proposal)
            if self.better_elsewhere is not None:
                return
        if self.transform is not None:
            yaw = np.arctan2(proposal[1, 0], proposal[0, 0]) - np.arctan2(prior[1, 0], prior[0, 0])
            if (np.linalg.norm(prior[:3, 3] - proposal[:3, 3]) > .20 or
                    abs(np.arctan2(np.sin(yaw), np.cos(yaw))) > np.deg2rad(2)):
                return
        return reference, proposal @ np.linalg.inv(frame) @ odometry

    def observe(self, stamp, index, frame, odometry, local_map, points, body_points):
        if self.transform is None:
            self._latest = (stamp, index, frame, odometry, local_map, points, body_points)
        shared = self._surfaces is not None and self.transform is not None
        if shared:
            prior = self.transform @ local_map
            observed = self._surfaces.align(body_points, prior)
            if observed is None:
                return
            reference = None
        else:
            prior = None
            searching = self.active and self.anywhere
            if searching and self._pending is not None:
                if not self._pending[0].done():
                    return
                future, index, odometry, local_map = self._pending
                self._pending = None
                match, gated = future.result()
                self._pace(match, gated)
                if match is None:
                    return
                reference, observed = match
                return self._accept(stamp, index, odometry, local_map, reference, observed,
                                    False, None)
            if searching:
                # A search of the whole store takes seconds: try one keyframe per interval.
                if stamp - self._last_search < self._search_interval:
                    return
                self._last_search = stamp
            if self.active and self.prior is None:
                # Describe the incoming window at the same density as the stored archive.
                level_from_body = np.linalg.inv(frame) @ odometry
                points = body_points @ level_from_body[:3, :3].T + level_from_body[:3, 3]
            if searching and self._executor is not None:
                future = self._executor.submit(self._search, frame, odometry, local_map, points)
                self._pending = (future, index, odometry, local_map)
                return
            if searching:
                match, gated = self._search(frame, odometry, local_map, points)
                self._pace(match, gated)
            else:
                match = self._match(frame, odometry, local_map, points)
            if match is None:
                return
            reference, observed = match
        self._accept(stamp, index, odometry, local_map, reference, observed, shared, prior)

    def _search(self, frame, odometry, local_map, points):
        """One anywhere-search: the match, and whether a candidate passed the Scan Context
        gate (used for pacing). Runs on the worker thread with ``background``."""
        match = self._match(frame, odometry, local_map, points)
        gated = False
        if match is None:
            ranked = self.matcher.rank_anywhere(points, 1)
            gated = bool(ranked) and ranked[0][0] <= ANYWHERE_DESCRIPTOR_GATE
        return match, gated

    def _pace(self, match, gated):
        if match is not None:
            self._search_interval = ANYWHERE_INTERVAL_SEC
        elif gated:
            self._search_interval = min(2 * self._search_interval, ANYWHERE_MAX_INTERVAL_SEC)

    def close(self):
        """Stop the search worker; a search still running is waited for and its result dropped."""
        if self._executor is not None:
            self._executor.shutdown(wait=True)
            self._executor = None
            self._pending = None

    def release_unless_tracking(self):
        """Release the stored keyframes once anchored when nothing will register against them
        again (no tracking and no shared-surface alignment)."""
        if (self.transform is not None and not self.track and self._surfaces is None and
                self.matcher is not None):
            self.release()

    def release(self):
        """Drop the stored keyframes (the matcher and shared surfaces) once the session is over;
        the anchor, its transform and the tracking observations stay."""
        self.close()
        self.matcher = None
        self._surfaces = None

    def _accept(self, stamp, index, odometry, local_map, reference, observed, shared, prior):
        if self.transform is None and self.anywhere:
            candidate = observed @ np.linalg.inv(local_map)
            if self._candidate is None or not _agrees(self._candidate, candidate, .5, 2.):
                self._candidate = candidate
                return
        if self.transform is None:
            self._latest = None
            self.transform = observed @ np.linalg.inv(local_map)
            self._initial_odometry = observed @ np.linalg.inv(odometry)
            self.anchor_stamp = stamp
        if self.track:
            self._observations.append((index, reference, observed))
            poses, _ = self._solve(index + 1)
            corrected = poses[-1]
            if shared:
                # Dampen the live correction about the current keyframe; retain the full
                # measurement in the graph used to export and reopen the committed store.
                rotations = Rotation.from_matrix([prior[:3, :3], corrected[:3, :3]])
                corrected[:3, :3] = Slerp([0, 1], rotations)(.35).as_matrix()
                corrected[:3, 3] = .65 * prior[:3, 3] + .35 * corrected[:3, 3]
            self.transform = corrected @ np.linalg.inv(local_map)

    def _solve(self, count):
        return self.matcher.optimize_tracking(self._odometry[:count], self._initial_odometry,
                                              self._observations)

    def write(self, directory, count):
        if not self._observations:
            return
        if count != len(self._odometry):
            raise RuntimeError('tracking poses do not match the stored submaps')
        poses, graph = self._solve(count)
        directory = Path(directory)
        np.save(directory / 'store_submap_poses.npy', poses, allow_pickle=False)
        (directory / 'store_tracking_graph.g2o').write_text(graph, encoding='utf-8')

    @property
    def tracking_observations(self):
        return len(self._observations)

    @property
    def shared_observations(self):
        return sum(reference is None for _, reference, _ in self._observations)

    @property
    def active(self):
        return not self.expired and self.transform is None

    def store_pose(self, pose):
        transform = self.transform @ pose_matrix(pose)
        return [*transform[:3, 3], *Rotation.from_matrix(transform[:3, :3]).as_quat()]
