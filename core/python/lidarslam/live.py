"""Live mapping without ROS 2: feed IMU and LiDAR messages as they arrive, get poses as they go.

A :class:`Session` is the one-pass mapping (:mod:`lidarslam.mapping`) driven message by message
instead of over a log: RKO-LIO registers each scan, its deskewed scan and odometry go to the
graph_based_slam backend at once, and the backend reports every scan's *live* pose: the odometry
pose corrected by the latest pose-graph optimization its background worker has finished, which
is what a robot could use at that moment (the backend's causal trajectory,
``trajectory_causal.tum``). :meth:`Session.finish` runs the backend's remaining stages and writes
the same files as ``python -m lidarslam map``. With ``store`` (:class:`lidarslam.store.Store`) the
finished session is added to that long-term map store and, as its first session, exported as the
store's Autoware bundle (milestone L2).

:func:`replay` plays a sensor log into a session, at the sensor's rate with ``realtime`` (the
playback waits for each message's log time), and records how far behind the data the poses came.
This is the "live" mode of docs/roadmap/long-term-mapping-2026-11.md (milestone L1).
"""

from __future__ import annotations

from array import array
from collections.abc import Sequence
from dataclasses import replace
import gc
import json
from pathlib import Path
import sys
import tempfile
import threading
import time
from typing import Any, Callable, Iterable

import numpy as np

from lidarslam import _core, depth_camera
from lidarslam.backend import barometer_handlers
from lidarslam.disk_writer import DiskWriter
from lidarslam.extension import as_extensions, DROP, Extension
from lidarslam.io import NAV_SAT_FIX, POINT_CLOUD2, SensorLog
from lidarslam.mapping import deskewed_cloud, odometry_message
from lidarslam.odometry import choose_deskew, choose_sensors, make_driver
from lidarslam.params import overridden_names, warn_unread_overrides
from lidarslam.store import NothingNew, SessionRefused, Store

# An update whose submaps stand more than this far above or below the stored sessions' (95th
# percentile where the paths overlap) is not added to the store (lidarslam.height_check).
MAX_HEIGHT_DRIFT_M = 1.5

LivePose = dict[str, Any]


class PoseLog(Sequence):
    """The live poses of a session, read like a list of the dicts ``on_pose`` gets. They are kept
    as numbers: a dict takes over 1 KB, and a run of hours has a pose for every scan. With
    ``spill_dir`` all but the latest are in a temporary file there; what cannot be written (a full
    disk) stays in memory."""

    _FIELDS = (('odometry', 1), ('map', 8), ('store_pose', 15))
    _WIDTH = 25
    _BLOCK = 1024  # poses written at once

    def __init__(self, spill_dir: str | Path | None = None):
        self._data = array('d')  # the latest poses
        self._store_frame = None
        self._file = self._writer = None
        # The full blocks before those: numbers until they are in the file, then None.
        self._blocks: list[array | None] = []
        self._lock = threading.Lock()  # the file's position
        if spill_dir is not None:
            try:
                self._file = tempfile.TemporaryFile(dir=spill_dir, buffering=0)
                self._writer = DiskWriter()
            except OSError:
                pass

    def _row(self, pose: LivePose) -> array:
        nothing = [float('nan')] * 7
        row = array('d', [pose['stamp_sec'], *pose['odometry'], *pose['map'],
                          *pose.get('store_pose', nothing), pose['new_submap'],
                          pose['submaps'], pose['corrections_applied']])
        self._store_frame = pose.get('store_frame', self._store_frame)
        return row

    def append(self, pose: LivePose) -> None:
        row = self._row(pose)
        # Here and not once it is full: the latest pose is always in memory.
        if self._file is not None and len(self._data) == self._BLOCK * self._WIDTH:
            self._blocks.append(self._data)
            self._data = array('d')
            self._writer.post(self._spill, len(self._blocks) - 1)
        self._data.extend(row)

    def replace_last(self, pose: LivePose) -> None:
        self._data[-self._WIDTH:] = self._row(pose)

    def _spill(self, index: int) -> None:
        data = self._blocks[index].tobytes()
        try:
            with self._lock:
                self._file.seek(index * len(data))
                written = self._file.write(data)
        except OSError:
            return
        if written == len(data):
            self._blocks[index] = None

    def flush(self) -> None:
        """Waits until the poses to be written are in the file."""
        if self._writer is not None:
            self._writer.flush()

    def _read(self, block: int, first: int = 0, count: int | None = None) -> np.ndarray:
        """``count`` poses (all without it) of a block, from its ``first`` on (N x 25)."""
        data = self._data if block == len(self._blocks) else self._blocks[block]
        if data is None:
            count = self._BLOCK - first if count is None else count
            size = self._WIDTH * 8
            with self._lock:
                self._file.seek((block * self._BLOCK + first) * size)
                data = self._file.read(count * size)
            if len(data) != count * size:
                raise OSError('cannot read the temporary file of the poses')
            return np.frombuffer(data).reshape(-1, self._WIDTH)
        stop = None if count is None else (first + count) * self._WIDTH
        return np.array(data[first * self._WIDTH:stop], dtype=float).reshape(-1, self._WIDTH)

    def __len__(self) -> int:
        return len(self._blocks) * self._BLOCK + len(self._data) // self._WIDTH

    def __iter__(self):
        for block in range(len(self._blocks) + 1):
            for row in self._read(block).tolist():
                yield self._pose(row)

    def __getitem__(self, index):
        if isinstance(index, slice):
            return [self[i] for i in range(*index.indices(len(self)))]
        if not -len(self) <= index < len(self):
            raise IndexError('no such pose')
        # Without a file everything is in the last block.
        index %= len(self)
        block = min(index // self._BLOCK, len(self._blocks))
        return self._pose(self._read(block, index - block * self._BLOCK, 1)[0].tolist())

    def _pose(self, row: list[float]) -> LivePose:
        pose = {'stamp_sec': row[0]}
        for name, at in self._FIELDS:
            if row[at] == row[at]:
                pose[name] = row[at:at + 7]
        if 'store_pose' in pose:
            pose['store_frame'] = self._store_frame
        pose.update(new_submap=bool(row[22]), submaps=int(row[23]),
                    corrections_applied=int(row[24]))
        return pose

    def __eq__(self, other) -> bool:
        return list(self) == list(other)

    def table(self, name: str) -> np.ndarray:
        """Stamp and pose ``name`` of every pose that has one (N x 8)."""
        at = dict(self._FIELDS)[name]
        table, count = np.empty((len(self), 8)), 0
        for block in range(len(self._blocks) + 1):
            rows = self._read(block)[:, [0, *range(at, at + 7)]]
            rows = rows[~np.isnan(rows[:, 1])]
            table[count:count + len(rows)] = rows
            count += len(rows)
        return table[:count]


class Session:
    """One live mapping session.

    ``odometry_params``: the RKO-LIO node's parameters; ``backend_params``: graph_based_slam's (as
    for :func:`lidarslam.mapping.run`). ``on_pose(pose)`` gets every scan's live pose as a dict:
    ``stamp_sec``, ``odometry`` and ``map`` (``[x, y, z, qx, qy, qz, qw]``), ``new_submap``,
    ``submaps``, ``corrections_applied``. The backend writes its files to ``out_dir`` at
    :meth:`finish`; with ``store`` (a :class:`lidarslam.store.Store` or its path, created when
    missing) the session is also added to that map store. ``initial_pose`` places the new
    odometry frame in an existing store as position and quaternion. After startup registration
    is accepted, subsequent callbacks also carry ``store_pose`` and ``store_frame``.
    ``track_store`` enables experimental inter-session factors after startup and stores the
    resulting absolute submap poses with the session.
    ``track_shared_surfaces`` enables tracking and uses geometry seen in multiple stored
    sessions when a shared registration target can be built.
    ``detect_changes`` accumulates removal evidence from anchored keyframe scans; with
    ``correct_tilt`` or ``height_profile`` they are traced before the commit, where the
    corrected session places them. Together with ``drop_covered`` or ``drop_stored`` only the latest
    scans of each place are traced, from files in ``out_dir``, and only the decisions that change
    the map are stored; a session without a new submap is then still added, with one submap, when
    something has to leave the map.
    ``filter_new_points`` also masks new voxels without repeated scan support in exports.
    ``refine_visibility`` also counts free space before the first hit for new submaps.
    ``max_height_drift`` (metres; None or 0 turns it off) keeps an anchored session out of the
    store when its submaps disagree in height with the stored sessions where the paths overlap
    (:mod:`lidarslam.height_check`); its outputs stay in ``out_dir`` and the summary says why.
    ``correct_tilt`` first corrects an anchored session's store transform by the roll, pitch and
    height that best fit its submaps to the stored sessions' where the paths overlap
    (:func:`lidarslam.height_check.correct`; not with store tracking, whose submap poses are
    stored as tracked).
    ``level_first`` (off by default) turns the session that starts a store so that its map is
    level, by the vertical its IMU gives over the whole session (:mod:`lidarslam.store_level`; not
    with GNSS, which gives the map its frame). Its entry then has a ``store_from_session``, too.
    Later sessions keep the frame of the store.
    ``height_profile`` then also lowers each submap by a height offset fitted along the session
    (:func:`lidarslam.height_check.profile`), for drift that grows inside it.
    ``start_near_first_submap`` searches for a verified startup pose within 5 m of the first
    stored submap, when the operator knows that the recording starts in that area.
    ``wait_for_initial_pose`` searches nothing until :meth:`set_initial_pose` gives the robot's
    pose. ``commit``: ``always`` adds the finished session to the store, ``anchored`` only when
    its place in the store is known (a store with a session in its own frame cannot be
    exported), ``never`` leaves the store as it is. ``spill_clouds`` keeps the submap clouds,
    and the live poses, in temporary files in ``out_dir`` instead of in memory, and writes
    ``odometry_tum.txt`` on the way. ``drop_covered`` keeps a place once: a
    submap that shows nothing the submaps driven earlier in this session do not show leaves the map
    and the pose graph (backend parameter ``drop_covered_submaps``). ``on_scan`` receives each
    odometry output with its deskewed scan, after the scan's pose. ``extensions``:
    :class:`lidarslam.extension.Extension` objects (``log_path`` is for their information).
    ``drop_stored`` adds only what is new to the store: once the session is corrected and checked,
    its submaps that show nothing the stored sessions do not show are left out, and a session that
    shows nothing new is not added at all (``store_nothing_new`` in the summary;
    :mod:`lidarslam.stored_cover`). The trajectories keep every pose.
    ``drop_moving`` leaves out of a session what moved while it was recorded, such as
    people: voxels of its submaps that its own latest scans of each place looked through at least
    four times, and four times as often as they hit them, from places at least 0.5 m apart, and
    within 0.45 m of those what they hit at most twice. What lies flat stays. It needs
    ``detect_changes`` with ``drop_covered`` or ``drop_stored``. It works for the session that
    starts a store too, but not for a later one that never found its place in the store.
    ``ignore_walking`` takes the points of people, and of whatever else of their size walks, out of
    each scan before the odometry sees it (``walking_heights``: what is looked at, relative to the
    LiDAR [m], above the floor and below the ceiling). In a long corridor people who keep the
    robot's pace make the odometry slip. The map does not get these points either;
    ``walking_points`` has those of the latest scan (LiDAR frame), which an obstacle layer needs.
    ``compact_windows`` stores the scans that later sessions are located against rounded to a few
    centimetres: about 0.2 times the space, and less time to write them. ``window_sessions``: once
    the session is committed, each place keeps those scans of only this many sessions, the latest
    (0: of all); the map keeps every submap.
    ``relocalize_anywhere`` searches every stored keyframe for as long as the session runs
    and anchors once two keyframes agree on the session's place in the store.
    ``background_search`` runs those searches, and the backend's loop search and graph
    optimizations, on worker threads, so a slow search does not stall tracking; the anchor and the
    live corrections then depend on wall-clock timing (a replay with it is not deterministic,
    though the backend's loop edges and final outputs are unchanged). :func:`replay` turns it on
    with ``realtime``.
    """

    def __init__(self, odometry_params: dict[str, Any], backend_params: dict[str, Any],
                 out_dir: str | Path, on_pose: Callable[[LivePose], None] | None = None,
                 log: Callable[[str, str], None] | None = None,
                 store: Store | str | Path | None = None,
                 initial_pose: list[float] | None = None,
                 track_store: bool = False, track_shared_surfaces: bool = False,
                 detect_changes: bool = False, filter_new_points: bool = False,
                 start_near_first_submap: bool = False, refine_visibility: bool = False,
                 relocalize_anywhere: bool = False, background_search: bool = False,
                 max_height_drift: float | None = MAX_HEIGHT_DRIFT_M,
                 correct_tilt: bool = True, height_profile: bool = True,
                 level_first: bool = False,
                 assess_update: bool = False, rollback_unless_update: bool = False,
                 keep_poses: bool = True, wait_for_initial_pose: bool = False,
                 commit: str = 'always', spill_clouds: bool = False,
                 drop_covered: bool = False, drop_stored: bool = False,
                 compact_windows: bool = False, window_sessions: int = 0,
                 drop_moving: bool = False, ignore_walking: bool = False,
                 walking_heights: tuple[float, float] = (-0.45, 1.3),
                 on_scan: Callable[[dict[str, Any]], None] | None = None,
                 extensions: Iterable[Extension] | None = None,
                 log_path: str | Path | None = None):
        if commit not in ('always', 'anchored', 'never'):
            raise ValueError("commit must be 'always', 'anchored' or 'never'")
        filter_new_points = filter_new_points or refine_visibility
        detect_changes = detect_changes or filter_new_points
        if not keep_poses and store is not None and commit != 'never':
            raise ValueError('a store session needs every pose: keep_poses must stay True')
        starts = [initial_pose is not None, start_near_first_submap, relocalize_anywhere,
                  wait_for_initial_pose]
        if sum(starts) > 1:
            raise ValueError('choose one of initial_pose, start_near_first_submap, '
                             'relocalize_anywhere and wait_for_initial_pose')
        localize = any(starts)
        if (track_store or track_shared_surfaces) and not localize:
            raise ValueError('store tracking requires a startup pose or launch-area search')
        drop_covered = drop_covered or bool(backend_params.get('drop_covered_submaps'))
        if drop_covered and (track_store or track_shared_surfaces or filter_new_points):
            raise ValueError('drop_covered cannot be combined with track_store, '
                             'track_shared_surfaces or filter_new_points: they need every submap')
        if drop_stored and (track_store or track_shared_surfaces or filter_new_points or
                            assess_update or rollback_unless_update):
            raise ValueError('drop_stored cannot be combined with track_store, '
                             'track_shared_surfaces, filter_new_points or assess_update: they '
                             'need every submap')
        if drop_stored and store is None:
            raise ValueError('drop_stored requires a store')
        self._drop_stored = drop_stored
        if drop_moving and not (detect_changes and (drop_covered or drop_stored)):
            raise ValueError('drop_moving requires detect_changes with drop_covered or drop_stored')
        self._drop_moving = drop_moving
        if window_sessions < 0:
            raise ValueError('window_sessions must not be negative')
        self._window_sessions = window_sessions
        self.out = Path(out_dir)
        self._store = (store if isinstance(store, Store) or store is None
                       else Store.open_or_create(store))
        if detect_changes and (self._store is None or (self._store.sessions and not localize)):
            raise ValueError('detect_changes requires a store and startup localization for updates')
        self._log = log
        self._commit = commit
        self._on_scan = on_scan
        self._odometry_params = dict(odometry_params)
        self.out.mkdir(parents=True, exist_ok=True)
        odometry_params = dict(odometry_params)
        odometry_params['publish_deskewed_scan'] = True
        overrides = overridden_names(backend_params)
        backend_params = dict(backend_params)
        extrinsic = odometry_params.get('extrinsic_lidar2base_quat_xyzw_xyz')
        if extrinsic is not None:
            backend_params['extrinsic_lidar2base_quat_xyzw_xyz'] = [float(v) for v in extrinsic]
        if odometry_params.get('extrinsic_imu2base_quat_xyzw_xyz') is not None:
            backend_params['extrinsic_imu2base_quat_xyzw_xyz'] = [
                float(v) for v in odometry_params['extrinsic_imu2base_quat_xyzw_xyz']]
        self.walking_points = np.zeros((0, 3), dtype=np.float32)
        self._walking = None
        if ignore_walking:
            lidar = [float(v) for v in extrinsic or (0., 0., 0., 1., 0., 0., 0.)]
            self._walking = _core.WalkingFilter(
                lidar[4:] + lidar[:4], *map(float, walking_heights),
                float(odometry_params.get('min_range', 1.0)))
        self._startup = None
        self._windows = None
        self._changes = None
        self._change_rows = None
        self._first_scans = None
        if self._store is not None and hasattr(_core, 'StoreRelocalizer'):
            from lidarslam.relocalization import KeyframeWindows
            lidar_pose = (list(extrinsic[4:]) + list(extrinsic[:4]) if extrinsic is not None
                          else [0., 0., 0., 0., 0., 0., 1.])
            self._windows = KeyframeWindows(lidar_pose, self.out, compact_windows)
        if localize:
            if self._store is None or not self._store.sessions:
                raise ValueError('startup localization requires a store with a committed session')
            from lidarslam.relocalization import StartupRelocalization
            aligned = self._store._aligned_sessions()
            self._startup = StartupRelocalization(aligned, initial_pose,
                                                   track=track_store or track_shared_surfaces,
                                                   shared_surfaces=track_shared_surfaces,
                                                   anywhere=relocalize_anywhere,
                                                   background=background_search,
                                                   waiting=wait_for_initial_pose)
            if detect_changes:
                from lidarslam.map_changes import MapChanges
                self._changes = MapChanges([path for path, _ in aligned],
                                           self._startup.matcher.session_poses(),
                                           self._windows.extrinsic, filter_new_points,
                                           refine_visibility,
                                           self.out / 'change_scans'
                                           if drop_covered or drop_stored else None)
        elif drop_moving:
            from lidarslam.map_changes import FirstSessionScans
            self._first_scans = FirstSessionScans(self._windows.extrinsic,
                                                  self.out / 'change_scans')
        # The first session of a store gives the map its vertical: take it from the IMU.
        self._accelerometer = None
        if level_first and self._store is not None and not self._store.sessions:
            from lidarslam.store_level import Accelerometer
            self._accelerometer = Accelerometer()
        self._track_shared_surfaces = track_shared_surfaces
        self._max_height_drift = max_height_drift
        # After the commit: whether the session should update the map
        # (lidarslam.update_assessment), and with rollback_unless_update, take it off the map
        # again when it should not.
        self._assess_update = assess_update or rollback_unless_update
        self._rollback_unless_update = rollback_unless_update
        if self._assess_update and self._store is None:
            raise ValueError('assess_update requires a store')
        self._correct_tilt = correct_tilt and not (track_store or track_shared_surfaces)
        self._height_profile = height_profile and not (track_store or track_shared_surfaces)
        if self._changes is not None:
            # The change evidence is traced where the session is committed, after the corrections.
            self._changes.defer = (self._correct_tilt or self._height_profile or
                                   self._changes.recent is not None)
        backend_params.setdefault('offline_map_bundle', True)
        backend_params.setdefault('bag_path', str(self.out / 'live'))
        backend_params['output_dir'] = str(self.out)
        backend_params['causal_trajectory_output'] = True
        if drop_covered:
            backend_params['drop_covered_submaps'] = True
        # The store keeps these parameters for later replays; the worker thread is a property of
        # this live run only.
        self._backend_params = backend_params
        if background_search:
            backend_params = {**backend_params, 'background_loop_search': True}
        if spill_clouds:
            spill = self.out / 'submap_clouds.spill'
            backend_params = {**backend_params, 'submap_cloud_spill_path': str(spill),
                              'heap_trim_interval_submaps': 10}

        self._base_frame = str(odometry_params.get('base_frame', ''))
        self._odom_frame = str(odometry_params.get('odom_frame') or 'odom')
        self._lidar_frame = str(odometry_params.get('lidar_frame') or '')
        self._driver = make_driver(odometry_params)
        if spill_clouds:  # RKO-LIO's own poses go to their file on the way
            self._driver.stream_tum(str(self.out / 'odometry_tum.txt'), PoseLog._BLOCK)
        self._pipeline = _core.BackendPipeline(backend_params, log)
        if not self._pipeline.configure():
            raise RuntimeError('the backend could not be configured (see its log)')
        warn_unread_overrides(overrides, self._pipeline.requested_parameters, log)
        self._on_pose = on_pose
        # Their on_message is for whoever reads the topics, as replay() does.
        self.extensions = as_extensions(extensions)
        self.extensions.start('live', log_path, self.out, odometry_params, backend_params, log)
        self.extensions.attach(self._pipeline)
        self._pipeline.set_live_pose_listener(self._pose)
        if self._store is not None:
            self._pipeline.keep_session_map(True)
        self._pipeline.begin()
        # keep_poses=False keeps only the first and the latest pose: a long live run (lifelong
        # mapping, docs/roadmap/edge-lifelong-2026-12.md) then does not grow by 200 bytes per scan.
        # A store session or replay()'s report needs every pose.
        self._keep_poses = keep_poses
        self.pose_count = 0
        self.poses = PoseLog(self.out if spill_clouds and keep_poses else None)
        self.imu_messages = 0
        self.lidar_messages = 0
        self._finished = False

    @property
    def lidar_topic(self) -> str:
        return self._driver.lidar_topic

    @property
    def imu_topic(self) -> str:
        return self._driver.imu_topic

    @property
    def lidar_only(self) -> bool:
        """Whether the odometry runs without an IMU (``lidar_only``): do not call add_imu then."""
        return self._driver.lidar_only

    @property
    def uses_gnss(self) -> bool:
        return self._pipeline.uses_gnss

    @property
    def gnss_topic(self) -> str:
        return self._pipeline.gnss_topic

    def decide_exploration(self, x: float, y: float) -> dict[str, Any]:
        """Return the explorer's next goal for a robot at (x, y) in the odometry frame.

        Needs the backend parameters ``pose_uncertainty_timeline`` and
        ``active_exploration_timeline`` (and no background search). The dict has ``status``
        (``goal``, ``exploration_done``, ``no_reachable_goal``, ``disabled``, ``no_submaps``),
        ``kind``, ``goal``, ``path`` (odometry frame), ``path_length``, ``revisit_mode``,
        ``newest_sigma`` and counts.
        """
        return self._pipeline.decide_exploration(x, y)

    def reject_exploration_goal(self, x: float, y: float) -> None:
        """Tell the explorer that the robot could not reach this goal (odometry frame)."""
        self._pipeline.reject_exploration_goal(x, y)

    def exploration_grid(self) -> dict[str, Any]:
        """Return the explorer's coverage grid (see ``decide_exploration``).

        ``cells`` holds bytes, 0 unknown / 1 free / 2 occupied, row by row (y outer) from cell
        (``x0``, ``y0``); a cell's integer coordinates are floor(world / ``resolution``).
        """
        return self._pipeline.exploration_grid()

    @property
    def anchored(self) -> bool:
        """Whether the session's place in the store is known (always without localization)."""
        return self._startup is None or self._startup.transform is not None

    def set_initial_pose(self, x: float, y: float, yaw: float, z: float | None = None) -> bool:
        """Give the robot's present pose in the store, within 2 m and 20 degrees, while the
        session runs (an operator's estimate, a dock). It replaces the start mode the session was
        opened with and is verified against the stored map at once and at every new submap until
        the session anchors; it does not expire. It is refused while another place of the map
        fits better (:attr:`better_elsewhere`). Without ``z`` the height of the nearest stored
        submap is taken. Returns whether the session is anchored now.
        """
        from lidarslam.relocalization import pose_matrix
        if self._startup is None:
            raise RuntimeError('the session does not localize in a store')
        if not np.isfinite([x, y, yaw, 0. if z is None else z]).all():
            raise ValueError('the initial pose must be finite')
        if not self.poses:
            raise RuntimeError('no odometry yet')
        if z is None:
            z = self._startup.stored_height(x, y)
        robot = pose_matrix([x, y, z, 0., 0., np.sin(yaw / 2), np.cos(yaw / 2)])
        odometry = pose_matrix(self.poses[-1]['odometry'])
        heading = np.arctan2(odometry[1, 0], odometry[0, 0])
        level = pose_matrix([*odometry[:3, 3], 0., 0., np.sin(heading / 2), np.cos(heading / 2)])
        return self._startup.set_prior(robot @ np.linalg.inv(level))

    @property
    def better_elsewhere(self) -> list[float] | None:
        """``[x, y, yaw]`` in the store where the robot's surroundings fit better than at the
        given start pose, which was refused for it; None when that was not the reason. Where
        places look alike it need not be the right one."""
        place = self._startup.better_elsewhere if self._startup is not None else None
        if place is None:
            return None
        return [float(place[0, 3]), float(place[1, 3]), float(np.arctan2(place[1, 0], place[0, 0]))]

    def _pose(self, pose: LivePose) -> None:
        if self._startup is not None:
            if self._startup.transform is not None:
                pose['store_pose'] = self._startup.store_pose(pose['map'])
                pose['store_frame'] = self._store.frame
        if pose['new_submap']:
            if self._windows is not None:
                self._windows.add_keyframe(pose)
            if self._startup is not None:
                self._startup.add_keyframe(pose)
        self.pose_count += 1
        if self._keep_poses or len(self.poses) < 2:
            self.poses.append(pose)
        else:
            self.poses.replace_last(pose)
        if self._on_pose is not None:
            self._on_pose(pose)
        self.extensions.pose(pose)

    def _forward(self) -> None:
        for output in self._driver.take_outputs():
            if self._walking is not None:
                self._walking.add_pose(output['time_ns'], output['pose'])
            if self._windows is not None:
                self._windows.add_scan(output)
            lidar_frame = self._lidar_frame.lstrip('/')
            previous_count = self.pose_count
            # The ROS 2 offline node publishes the frame first, then the odometry.
            self._pipeline.add_cloud(deskewed_cloud(output, lidar_frame))
            self._pipeline.add_odometry(odometry_message(output, self._odom_frame,
                                                         self._base_frame))
            if self._on_scan is not None:
                self._on_scan(output)
            self.extensions.odometry(output)
            if self._windows is not None:
                stamp = output['time_ns'] * 1e-9
                for window in self._windows.advance(stamp):
                    if self._startup is not None:
                        self._startup.observe(stamp, *window)
            if self._changes is not None or self._first_scans is not None:
                pose = self.poses[-1] if self.pose_count > previous_count else None
                if self._changes is not None:
                    self._changes.observe(pose, output['deskewed_scan'], self._startup)
                else:
                    self._first_scans.observe(pose, output['deskewed_scan'])

    def add_imu(self, imu: Any) -> None:
        """An IMU message (``lidarslam._core.Imu``, as :class:`lidarslam.io.SensorLog` reads)."""
        if self._startup is not None:
            self._startup.receive(imu.header)
        imu = self.extensions.imu(imu)
        if imu is DROP:
            return
        if self._pipeline.uses_imu:
            self._pipeline.add_imu(imu)
        if self._accelerometer is not None:
            self._accelerometer.add(imu)
        self._driver.add_imu(imu)
        self.imu_messages += 1
        self._forward()

    def add_lidar(self, cloud: Any) -> None:
        """A LiDAR scan (``lidarslam._core.PackedCloud`` with per-point time)."""
        if self._startup is not None:
            self._startup.receive(cloud.header)
        cloud = self.extensions.scan(cloud)
        if cloud is DROP:
            return
        if not self._lidar_frame:
            self._lidar_frame = cloud.header.frame_id
        if self._walking is not None:
            cloud, self.walking_points = self._walking.remove(cloud)
        self._driver.add_lidar(cloud)
        self.lidar_messages += 1
        self._forward()

    def barometer_handlers(self, types: dict[str, str | None]) -> dict[str, Callable[[Any], None]]:
        """The backend's barometer topics in a log, and what takes their FluidPressure messages."""
        return barometer_handlers(self._pipeline, types)

    def add_gnss_fix(self, fix: Any) -> None:
        """A NavSatFix of the backend's ``gnss_topic`` (used with ``use_gnss``)."""
        self._pipeline.add_gnss_fix(fix)

    def _write_store_session(self, directory: str) -> int:
        count = self._pipeline.write_session_map(directory)
        if self._windows is not None:
            self._windows.write(directory, self._pipeline.kept_submaps())
        if self._startup is not None and self._startup.track:
            self._startup.write(directory, count)
        if self._change_rows is not None:
            self._changes.write(directory, self._change_rows)
        return count

    def changes(self) -> dict[str, Any]:
        """Return the current evidence for the committed reference sessions."""
        if self._changes is None:
            return {'references': [], 'rows': []}
        return {'references': list(self._changes.references), 'rows': self._changes.rows()}

    def finish(self) -> dict[str, Any]:
        """Runs the backend's remaining stages and writes its files; returns a summary."""
        return self.extensions.finish(self._finish())

    def _finish(self) -> dict[str, Any]:
        if self._finished:
            raise RuntimeError('the session is already finished')
        self._finished = True
        self.poses.flush()
        if self._startup is not None:
            self._startup.close()
        self._driver.write_tum(str(self.out / 'odometry_tum.txt'))
        if not self._pipeline.finish():
            raise RuntimeError('the backend failed (see its log)')
        if self._windows is not None:
            for _ in self._windows.advance(float('inf')):
                pass
            self._windows.flush()
        summary = {
            'output_dir': str(self.out),
            'live_poses': self.pose_count,
            'imu_messages': self.imu_messages,
            'lidar_messages': self.lidar_messages,
            'dropped_trailing_frames': self._driver.pending_lidar_frames,
        }
        skipped = None
        if self._store is not None and self._commit == 'never':
            skipped = 'commit is off'
        elif self._store is not None and self._commit == 'anchored' and not self.anchored:
            skipped = 'the session was never anchored in the store'
        if skipped is not None:
            for scans in (self._changes, self._first_scans):
                if scans is not None:
                    scans.close()
            summary['store_refused'] = skipped
            if self._log is not None:
                self._log('WARN', f'store: session not added: {skipped}')
            return summary
        if self._store is not None:
            info = {'live_poses': self.pose_count, 'lidar_messages': self.lidar_messages,
                    'first_stamp_sec': self.poses[0]['stamp_sec'] if self.poses else None,
                    'last_stamp_sec': self.poses[-1]['stamp_sec'] if self.poses else None}
            if self._startup is not None:
                summary['store_start_stamp_sec'] = self._startup.first_stamp
                summary['store_anchor_stamp_sec'] = self._startup.anchor_stamp
                if self._startup.track:
                    summary['store_tracking_observations'] = self._startup.tracking_observations
                if self._track_shared_surfaces:
                    shared_count = self._startup.shared_observations
                    info['shared_surface_observations'] = shared_count
                    summary['store_shared_surface_observations'] = shared_count
                if self._startup.transform is not None:
                    info['store_from_session'] = self._startup.transform.tolist()
                    summary['store_from_session'] = info['store_from_session']
                    if self._changes is not None:
                        info['map_change_evidence'] = True
                        if self._changes.refined_visibility:
                            info['map_change_refined_visibility'] = True
                        if not self._changes.defer:
                            self._change_rows = self._changes.rows()
                            summary['store_removed_voxels'] = int(
                                (self._change_rows[:, 8] == 2).sum())
            before_commit = None
            if self._first_scans is not None:
                def before_commit(directory: str) -> None:
                    self._drop_what_moved(directory, summary)
            elif ((self._correct_tilt or self._height_profile or self._max_height_drift or
                 self._drop_stored or (self._changes is not None and self._changes.defer)) and
                    info.get('store_from_session') is not None):
                aligned = self._store._aligned_sessions()

                def before_commit(directory: str) -> dict[str, Any] | None:
                    from lidarslam.height_check import (
                        check, correct, profile, StoredGround, submap_poses)
                    # The session is written: what the backend holds is no longer needed.
                    self._pipeline = None
                    gc.collect()
                    _core.release_free_memory()
                    ground = StoredGround(aligned)
                    updates = None
                    deferred = self._changes is not None and self._changes.defer
                    if deferred:
                        anchored = submap_poses([directory], [info['store_from_session']])[0]
                    if self._correct_tilt:
                        result = correct(aligned, directory, info['store_from_session'], ground)
                        summary['store_tilt_correction'] = {
                            k: v for k, v in result.items() if k != 'store_from_session'}
                        if result['corrected']:
                            updates = {'store_from_session': result['store_from_session'],
                                       'store_from_session_uncorrected':
                                           info['store_from_session'],
                                       'store_tilt_correction':
                                           summary['store_tilt_correction']}
                            summary['store_from_session'] = result['store_from_session']
                    transform = (updates or info)['store_from_session']
                    if self._height_profile:
                        result = profile(aligned, directory, transform, ground)
                        summary['store_height_profile'] = result
                        if result['corrected']:
                            updates = {**(updates or {}), 'store_height_profile': result}
                    if self._max_height_drift:
                        result = check(aligned, directory, transform, self._max_height_drift,
                                       ground)
                        summary['store_height_check'] = result
                        if result['refused']:
                            raise SessionRefused(
                                f"{result['p95_abs_dz_m']} m height difference (95th percentile "
                                f"over {result['compared_submaps']} submaps) to the stored "
                                f"sessions, above {self._max_height_drift} m")
                    ground = None
                    masks = None
                    if deferred and self._changes.recent is not None:
                        gc.collect()
                        _core.release_free_memory()
                        placed = submap_poses([directory], [transform])[0]
                        moving = self._changes.trace_recent(
                            anchored, placed, directory if self._drop_moving else None)
                        if moving is not None:
                            _core.drop_stored_voxels(directory, moving)
                            summary['store_moving_voxels'] = len(moving)
                        masks = self._save_changes(directory, placed, summary)
                        if not len(self._change_rows):
                            updates = {**(updates or {}), 'map_change_evidence': False}
                    elif deferred:
                        corrections = None
                        if updates:
                            placed = submap_poses([directory], [transform])[0]
                            corrections = placed @ np.linalg.inv(anchored)
                        self._changes.trace(corrections)
                        self._change_rows = self._changes.rows()
                        self._changes.write(directory, self._change_rows)
                        summary['store_removed_voxels'] = int(
                            (self._change_rows[:, 8] == 2).sum())
                    if self._drop_stored:
                        dropped = self._drop_stored_submaps(directory, transform, summary, masks)
                        updates = {**(updates or {}), **dropped}
                    return updates
            summary['store'] = str(self._store.path)
            if self._accelerometer is not None:
                self._level(info, summary)
            try:
                entry = self._store.add_session(self._write_store_session,
                                                self._odometry_params, self._backend_params, info,
                                                export=False, log=self._log,
                                                before_commit=before_commit)
            except NothingNew as covered:
                summary.pop('store_removed_voxels', None)
                summary['store_nothing_new'] = str(covered)
                if self._log is not None:
                    self._log('INFO', f'store: session not added: {covered}')
                return summary
            except SessionRefused as refused:
                if self._changes is not None:
                    self._changes.close()
                summary['store_refused'] = str(refused)
                if self._log is not None:
                    self._log('WARN', f'store: session not added: {refused}')
                return summary
            summary['store_session'] = entry['id']
            for s in summary.get('store_height_profile', {}).get('unverified_stretches', []):
                message = (f"store: session {entry['id']}: submaps {s['first_submap']}-"
                           f"{s['last_submap']} were {'raised' if s['raised_m'] > 0 else 'lowered'}"
                           f" by up to {abs(s['raised_m'])} m on little shared ground; "
                           'their height is not verified')
                if self._log is not None:
                    self._log('WARN', message)
                else:
                    print(f'[WARN] {message}', file=sys.stderr)
            if self._changes is not None and self._changes.suppressed_new_voxels is not None:
                summary['store_suppressed_new_voxels'] = self._changes.suppressed_new_voxels
            # The export reads every stored session again: release what this session holds of
            # the store first (the relocalizer's keyframes, the change evidence, the backend).
            if self._startup is not None:
                self._startup.release()
            self._changes = self._change_rows = self._windows = self._pipeline = None
            gc.collect()
            _core.release_free_memory()
            if self._assess_update and self._assess(entry['id'], summary):
                return summary
            if self._window_sessions and info.get('store_from_session') is not None:
                from lidarslam.relocalization import thin_windows
                summary['store_dropped_windows'] = thin_windows(
                    self._store._aligned_sessions(), self._window_sessions)
            self._store.export(log=self._log)
        return summary

    def _level(self, info: dict[str, Any], summary: dict[str, Any]) -> None:
        """Turns the session that starts the store so that the map is level."""
        from lidarslam.store_level import from_run
        samples, self._accelerometer = self._accelerometer.samples(), None
        if self._store.sessions or self._pipeline.uses_gnss:
            return  # another robot started the map, or GNSS gives its frame
        transform, result = from_run(
            self.out, samples, self._odometry_params.get('extrinsic_imu2base_quat_xyzw_xyz'))
        summary['store_level'] = info['store_level'] = result
        if transform is not None:
            info['store_from_session'] = summary['store_from_session'] = transform.tolist()
        if self._log is not None:
            self._log('INFO', f'store: the map is turned level by {result["tilt_deg"]:.2f} degrees'
                      if result['levelled'] else
                      f'store: the map keeps the tilt of the odometry: {result["reason"]}')

    def _drop_what_moved(self, directory: str, summary: dict[str, Any]) -> None:
        """Takes what moved out of the written session that starts the store."""
        from lidarslam.height_check import submap_poses
        # The session is written: what the backend holds is no longer needed.
        self._pipeline = None
        gc.collect()
        _core.release_free_memory()
        optimized = self.out / 'trajectory_optimized.tum'
        moving = self._first_scans.trace(
            directory, submap_poses([directory], [np.eye(4).tolist()])[0],
            lambda stamps, poses: optimized_poses(stamps, poses, optimized))
        _core.drop_stored_voxels(directory, moving)
        summary['store_moving_voxels'] = len(moving)

    def _save_changes(self, directory: str, placed: np.ndarray,
                      summary: dict[str, Any]):
        """Saves the decisions that change the map with the written session; returns the removal
        masks of the stored sessions with them."""
        from lidarslam import stored_cover
        from lidarslam.map_changes import decide, removal_masks
        sessions = stored_cover.aligned_sessions(self._store)
        index = {entry['id']: i for i, entry in enumerate(sessions)}
        references = [index[name] for name in self._changes.references]
        masks = removal_masks(self._store, sessions)
        self._change_rows = self._changes.changed_rows(
            directory, placed, masks, references)
        if len(self._change_rows):
            self._changes.write(directory, self._change_rows)
            decide(masks, references, self._change_rows)
        summary['store_removed_voxels'] = int((self._change_rows[:, 8] == 2).sum())
        summary['store_restored_voxels'] = int((self._change_rows[:, 8] == 1).sum())
        return masks

    def _drop_stored_submaps(self, directory: str, transform, summary: dict[str, Any],
                             masks=None) -> dict[str, Any]:
        """Takes the submaps the stored sessions cover out of the written session. A session that
        only takes things out of the map keeps the submap that shows most."""
        from lidarslam import stored_cover
        rows = stored_cover.coverage(self._store, directory, transform, self._backend_params, masks)
        kept = np.flatnonzero(rows[:, 3] == 0).tolist()
        summary['store_cover'] = {'driven_submaps': len(rows), 'new_submaps': len(kept)}
        if not kept and len(rows) and self._change_rows is not None and len(self._change_rows):
            kept = [int(np.argmax(rows[:, 1]))]
        if not kept:
            raise NothingNew(f'the store already shows all of its {len(rows)} submaps')
        if len(kept) < len(rows):
            stored_cover.keep(directory, kept, transform)
        return {'submaps': len(kept), 'driven_submaps': len(rows)}

    def _assess(self, session_id: str, summary: dict[str, Any]) -> bool:
        """Assesses the committed session (``store_update`` in the summary, the report in
        ``update_assessment/``); with ``rollback_unless_update``, takes it off the map when it
        should not update it. Returns whether it was taken off (the store is then exported)."""
        from lidarslam import update_assessment
        if len(self._store.sessions) < 2:
            summary['store_update'] = {'recommendation': 'first_session'}
            return False
        try:
            assessment = update_assessment.assess(self._store, session_id)
        except ValueError as error:  # not anchored: nothing to compare in the store frame
            summary['store_update'] = {'error': str(error)}
            if self._log is not None:
                self._log('WARN', f'store: update not assessed: {error}')
            return False
        report = update_assessment.write(assessment, self.out / 'update_assessment')
        recommendation = assessment['recommendation']
        summary['store_update'] = {'recommendation': recommendation,
                                   'reasons': assessment['reasons'],
                                   'notes': assessment['notes'],
                                   'possible_drift': assessment['possible_drift'],
                                   'cells': assessment['cells'],
                                   'voxels': assessment['voxels'], 'report': str(report)}
        if self._log is not None:
            level = 'INFO' if recommendation in ('keep', 'update') else 'WARN'
            self._log(level, f'store: session {session_id}: {recommendation} '
                             f'({"; ".join(assessment["reasons"])})')
            if assessment['possible_drift']:
                self._log('WARN', f'store: session {session_id}: {assessment["notes"][-1]}')
        if not self._rollback_unless_update or recommendation not in ('keep', 'inspect'):
            return False
        if self._store.sessions[-1]['id'] != session_id:
            # Another robot committed since: a rollback would take its session off instead.
            summary['store_update']['rollback_skipped'] = 'a later session was committed'
            return False
        self._store.rollback()
        summary['store_session_rolled_back'] = summary.pop('store_session')
        if self._log is not None:
            self._log('INFO', f'store: session {session_id} taken off the map ({recommendation})')
        return True


def optimized_poses(stamps: np.ndarray, poses: np.ndarray, keyframes: Path) -> np.ndarray:
    """The live ``poses`` (N x 4 x 4, at ``stamps``) moved as the backend's optimization moved
    the keyframe nearest each in time (``keyframes``: its TUM trajectory, keyframes at live
    stamps); unchanged without it."""
    if not keyframes.is_file():
        return poses
    from lidarslam.relocalization import pose_matrix
    rows = np.loadtxt(keyframes, ndmin=2)
    if not len(rows):
        return poses

    def nearest(sorted_stamps, wanted):
        at = np.searchsorted(sorted_stamps, wanted).clip(0, len(sorted_stamps) - 1)
        before = (at - 1).clip(0)
        closer = np.abs(sorted_stamps[before] - wanted) < np.abs(sorted_stamps[at] - wanted)
        return np.where(closer, before, at)

    correction = np.array([pose_matrix(r[1:]) for r in rows]) @ np.linalg.inv(
        poses[nearest(stamps, rows[:, 0])])
    return correction[nearest(rows[:, 0], stamps)] @ poses


def write_trajectories(session: Session, summary: dict[str, Any]) -> None:
    """Writes a finished session's trajectories to its output directory (``summary``: what
    :meth:`Session.finish` returned): ``trajectory_live.tum``, for a session localized in a store
    ``trajectory_store.tum`` (the live poses in the store frame) and, for one committed with a
    place in the store (also one that starts a store and was levelled),
    ``trajectory_committed.tum`` (every pose, as the store holds the session)."""
    out = session.out
    live = session.poses.table('map')
    _write_tum(out / 'trajectory_live.tum', live)
    if session._startup is not None:
        placed = session.poses.table('store_pose')
        path = out / 'trajectory_store.tum'
        if len(placed):
            _write_tum(path, placed)
        else:
            path.unlink(missing_ok=True)
    committed = out / 'trajectory_committed.tum'
    committed.unlink(missing_ok=True)
    if summary.get('store_session') and summary.get('store_from_session') and len(live):
        from scipy.spatial.transform import Rotation
        matrices = np.tile(np.eye(4), (len(live), 1, 1))
        matrices[:, :3, :3] = Rotation.from_quat(live[:, 4:]).as_matrix()
        matrices[:, :3, 3] = live[:, 1:4]
        poses = optimized_poses(live[:, 0], matrices, out / 'trajectory_optimized.tum')
        moved = session._store.committed_trajectory(summary['store_session'], poses)
        quat = Rotation.from_matrix(moved[:, :3, :3]).as_quat()
        _write_tum(committed, np.c_[live[:, 0], moved[:, :3, 3], quat])


def _write_tum(path: Path, rows: np.ndarray) -> None:
    with path.open('w', encoding='utf-8') as handle:
        for row in rows:
            handle.write(' '.join(f'{v:.9f}' for v in row) + '\n')


def replay(log_path: str | Path, odometry_params: dict[str, Any],
           backend_params: dict[str, Any], out_dir: str | Path, realtime: bool = False,
           speed: float = 1.0, log: Callable[[str, str], None] | None = None,
           store: Store | str | Path | None = None,
           initial_pose: list[float] | None = None,
           track_store: bool = False, track_shared_surfaces: bool = False,
           detect_changes: bool = False, filter_new_points: bool = False,
           start_near_first_submap: bool = False, refine_visibility: bool = False,
           relocalize_anywhere: bool = False,
           max_height_drift: float | None = MAX_HEIGHT_DRIFT_M,
           correct_tilt: bool = True, height_profile: bool = True,
           level_first: bool = False,
           assess_update: bool = False, rollback_unless_update: bool = False,
           extensions: Iterable[Extension] | None = None) -> dict[str, Any]:
    """Plays a sensor log into a :class:`Session` and writes its live trajectory and timing.

    With ``realtime`` each message is handed over no earlier than its log time after the first
    message, divided by ``speed``. Writes ``trajectory_live.tum`` (the live poses) and
    ``live_timing.json``. With ``realtime`` it records each pose's ``lag``: the wall time from
    the moment the pose's data time (the scan's end) was reached in the playback to the moment
    the pose was available; a live system keeps up when the lag stays small and does not grow.
    Store and tracking options are as for :class:`Session`. Once anchored,
    writes ``trajectory_store.tum`` for the poses available in the store frame after that decision;
    once committed, ``trajectory_committed.tum`` for every pose in the store frame as the session
    was committed (moved with the backend's optimized keyframes, its height corrections applied:
    the trajectory along the exported map).
    Processing time includes reading and dispatching sensor records and excludes playback sleep.
    Peak RSS is measured for the entire process on Linux and macOS.
    """
    out = Path(out_dir)
    lags: list[float] = []
    clock = {'wall_start': time.monotonic(), 'log_start_sec': None}
    anchor_wall_sec = None
    active_seconds = 0.0

    def on_pose(pose: LivePose) -> None:
        if realtime and clock['log_start_sec'] is not None:
            reached = clock['wall_start'] + (pose['stamp_sec'] - clock['log_start_sec']) / speed
            lags.append(time.monotonic() - reached)

    with SensorLog(log_path) as probe:
        types = {t.name: t.msgtype for t in probe.topics()}
    choose_sensors(odometry_params, types, log_path)
    depth_settings, odometry_params = depth_camera.split_parameters(odometry_params)
    choose_deskew(odometry_params, types, log_path)
    session = Session(odometry_params, backend_params, out, on_pose=on_pose, log=log,
                      store=store, initial_pose=initial_pose, track_store=track_store,
                      track_shared_surfaces=track_shared_surfaces, detect_changes=detect_changes,
                      filter_new_points=filter_new_points,
                      start_near_first_submap=start_near_first_submap,
                      relocalize_anywhere=relocalize_anywhere,
                      background_search=realtime,
                      refine_visibility=refine_visibility,
                      max_height_drift=max_height_drift, correct_tilt=correct_tilt,
                      level_first=level_first,
                      height_profile=height_profile, assess_update=assess_update,
                      rollback_unless_update=rollback_unless_update, extensions=extensions,
                      log_path=log_path)
    extensions = session.extensions
    topics = [session.lidar_topic] if session.lidar_only else [session.lidar_topic, session.imu_topic]
    depth = types.get(session.lidar_topic) == depth_camera.IMAGE
    if not depth and types.get(session.lidar_topic) != POINT_CLOUD2:
        raise KeyError(f'{session.lidar_topic}: not a {POINT_CLOUD2} topic of {log_path} '
                       f'(or {depth_camera.IMAGE} with depth)')
    extra = extensions.topics(types, topics)
    with SensorLog(log_path, depth=(session.lidar_topic, depth_settings) if depth else None,
                   as_read=extra) as sensor_log:
        gnss = session.uses_gnss and types.get(session.gnss_topic) == NAV_SAT_FIX
        if gnss:
            topics.append(session.gnss_topic)
        barometer = session.barometer_handlers(types)
        topics.extend(barometer)
        log_start = None
        clock['wall_start'] = time.monotonic()
        dispatched = clock['wall_start']
        for record in sensor_log.records({*topics, *extra}):
            if extensions.stopped:
                break
            active_seconds += time.monotonic() - dispatched
            if log_start is None:
                log_start = record.log_time_ns
                clock['log_start_sec'] = log_start * 1e-9
            if realtime:
                due = clock['wall_start'] + (record.log_time_ns - log_start) * 1e-9 / speed
                delay = due - time.monotonic()
                if delay > 0:
                    time.sleep(delay)
            dispatch_start = time.monotonic()
            if record.topic in extra:
                message = extensions.message(record)
                if message is DROP or record.topic not in topics:
                    dispatched = time.monotonic()
                    active_seconds += dispatched - dispatch_start
                    continue
                record = replace(record, message=message)
            if record.topic == session.lidar_topic:
                session.add_lidar(record.message)
            elif record.topic == session.imu_topic:
                session.add_imu(record.message)
            elif record.topic in barometer:
                barometer[record.topic](record.message)
            else:
                session.add_gnss_fix(record.message)
            if (session._startup is not None and anchor_wall_sec is None and
                    session._startup.anchor_stamp is not None):
                anchor_wall_sec = time.monotonic() - clock['wall_start']
            dispatched = time.monotonic()
            active_seconds += dispatched - dispatch_start
    data_sec = 0.0
    if session.poses:
        data_sec = session.poses[-1]['stamp_sec'] - session.poses[0]['stamp_sec']
    wall_sec = time.monotonic() - clock['wall_start']
    summary = session.finish()
    if session._startup is not None:
        summary['store_anchor_wall_sec'] = anchor_wall_sec
    finish_sec = time.monotonic() - clock['wall_start'] - wall_sec

    write_trajectories(session, summary)
    lags.sort()

    def percentile(values: list[float], q: float) -> float:
        return values[min(len(values) - 1, int(q * len(values)))] if values else 0.0

    peak_rss_mib = None
    if sys.platform in ('linux', 'darwin'):
        import resource
        rss = resource.getrusage(resource.RUSAGE_SELF).ru_maxrss
        peak_rss_mib = rss / (1024 ** (2 if sys.platform == 'darwin' else 1))
    stats = {
        'realtime': realtime, 'speed': speed, 'live_poses': len(session.poses),
        'data_seconds': round(data_sec, 3), 'stream_wall_seconds': round(wall_sec, 3),
        'finish_wall_seconds': round(finish_sec, 3),
        'processing_wall_seconds': round(active_seconds, 3),
        'mean_processing_seconds_per_scan': (
            active_seconds / session.lidar_messages if session.lidar_messages else None),
        'process_peak_rss_mib': peak_rss_mib,
        'lag_seconds': ({'p50': percentile(lags, 0.5), 'p95': percentile(lags, 0.95),
                         'max': lags[-1] if lags else 0.0} if realtime else None),
    }
    (out / 'live_timing.json').write_text(json.dumps(stats, indent=2) + '\n', encoding='utf-8')
    summary.update(stats)
    return summary
