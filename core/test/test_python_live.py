"""lidarslam live without ROS 2: a session fed message by message (CI smoke test).

Uses the static box-room log of test_python_odometry. A live session must give every scan a live
pose as it is processed, the live poses must be the backend's causal trajectory, and the files
the session writes at the end must be those of the one-pass mapping (``lidarslam map``) with
the causal trajectory switched on.
"""

from __future__ import annotations

import json
from pathlib import Path
import struct
import threading
import time
import zipfile
import zlib

import numpy as np
import pytest

lidarslam = pytest.importorskip('lidarslam')
core = pytest.importorskip('lidarslam._core')
if not (hasattr(core, 'OdometryDriver') and hasattr(core, 'BackendPipeline')):
    pytest.skip('lidarslam built without the frontend or the backend', allow_module_level=True)
if not hasattr(core.BackendPipeline, 'set_live_pose_listener'):
    pytest.skip('lidarslam built without live poses', allow_module_level=True)

from lidarslam import height_check, live, mapping, relocalization  # noqa: E402
from lidarslam.io import SensorLog, to_imu_sample  # noqa: E402
from test_python_mapping import ODOMETRY_PARAMS  # noqa: E402
from test_python_odometry import _write_log  # noqa: E402

BACKEND_PARAMS = {'registration_method': 'SMALL_GICP', 'ndt_num_threads': 1,
                  'submap_distance_threshold': 0.0}


def test_session_gives_a_live_pose_per_scan(tmp_path: Path) -> None:
    log = tmp_path / 'log'
    _write_log(log)
    poses: list[dict] = []
    session = live.Session(ODOMETRY_PARAMS, BACKEND_PARAMS, tmp_path / 'live',
                           on_pose=poses.append)
    with SensorLog(log) as sensor_log:
        for record in sensor_log.records([session.lidar_topic, session.imu_topic]):
            before = len(poses)
            if record.topic == session.imu_topic:
                session.add_imu(record.message)
            else:
                session.add_lidar(record.message)
            # Poses come out while the data goes in, never in a batch at the end.
            assert len(poses) - before <= 1
    summary = session.finish()
    assert summary['live_poses'] == len(poses) > 0
    for pose in poses:
        assert len(pose['odometry']) == len(pose['map']) == 7
        assert pose['submaps'] >= 1
    stamps = [pose['stamp_sec'] for pose in poses]
    assert stamps == sorted(stamps)

    # The live poses are the backend's causal trajectory.
    causal = (tmp_path / 'live' / 'trajectory_causal.tum').read_text().split('\n')
    causal = [[float(v) for v in line.split()] for line in causal if line]
    assert len(causal) == len(poses)
    for row, pose in zip(causal, poses):
        assert row[0] == pytest.approx(pose['stamp_sec'], abs=1e-9)
        assert row[1:] == pytest.approx(pose['map'], abs=1e-9)

    # And the files at the end are the one-pass mapping's.
    mapping.run(log, ODOMETRY_PARAMS, {**BACKEND_PARAMS, 'causal_trajectory_output': True},
                tmp_path / 'map')
    for name in ('odometry_tum.txt', 'trajectory_raw.tum', 'trajectory_optimized.tum',
                 'trajectory_causal.tum', 'map.pcd'):
        assert ((tmp_path / 'live' / name).read_bytes()
                == (tmp_path / 'map' / name).read_bytes()), name


def test_replay_writes_the_live_trajectory_and_timing(tmp_path: Path) -> None:
    log = tmp_path / 'log'
    _write_log(log)
    summary = live.replay(log, ODOMETRY_PARAMS, BACKEND_PARAMS, tmp_path / 'out',
                          realtime=True, speed=20.0)
    out = tmp_path / 'out'
    rows = [line for line in (out / 'trajectory_live.tum').read_text().split('\n') if line]
    assert len(rows) == summary['live_poses'] > 0
    timing = json.loads((out / 'live_timing.json').read_text())
    assert timing['realtime'] is True and timing['speed'] == 20.0
    assert timing['lag_seconds']['max'] >= timing['lag_seconds']['p50']


def test_background_loop_search_keeps_the_final_outputs(tmp_path: Path) -> None:
    # With the backend's loop search on a worker thread (live --realtime) the live corrections
    # depend on timing, but the loop edges and every output after the pass are the in-line ones.
    log = tmp_path / 'log'
    _write_log(log)
    params = {**BACKEND_PARAMS, 'causal_trajectory_output': True}
    mapping.run(log, ODOMETRY_PARAMS, params, tmp_path / 'inline')
    mapping.run(log, ODOMETRY_PARAMS, {**params, 'background_loop_search': True},
                tmp_path / 'worker')
    for name in ('odometry_tum.txt', 'trajectory_raw.tum', 'trajectory_optimized.tum',
                 'loop_edges.csv', 'map.pcd'):
        assert ((tmp_path / 'inline' / name).read_bytes()
                == (tmp_path / 'worker' / name).read_bytes()), name
    causal = (tmp_path / 'worker' / 'trajectory_causal.tum').read_text().split('\n')
    raw = (tmp_path / 'worker' / 'trajectory_raw.tum').read_text().split('\n')
    assert len([line for line in causal if line]) > 0 and len(raw) > 0


@pytest.mark.parametrize('background', [False, True])
def test_live_joint_registration_keeps_the_final_outputs(
        tmp_path: Path, background: bool) -> None:
    log = tmp_path / 'log'
    _write_log(log)
    params = {**BACKEND_PARAMS, 'causal_trajectory_output': True,
              # The robot of the log stands still.
              'joint_registration_min_travel': 0.001}
    mapping.run(log, ODOMETRY_PARAMS, params, tmp_path / 'without')
    messages: list[str] = []
    mapping.run(log, ODOMETRY_PARAMS,
                {**params, 'live_joint_registration': True, 'background_loop_search': background},
                tmp_path / 'with', log=lambda _, text: messages.append(text))
    line = next(m for m in messages if m.startswith('Live joint registration'))
    assert int(line.split(' pairs')[0].split()[-1]) > 0, line
    for name in ('trajectory_raw.tum', 'trajectory_optimized.tum', 'loop_edges.csv', 'map.pcd'):
        assert ((tmp_path / 'without' / name).read_bytes()
                == (tmp_path / 'with' / name).read_bytes()), name


def test_live_joint_registration_needs_a_live_trajectory(tmp_path: Path) -> None:
    log = tmp_path / 'log'
    _write_log(log)
    with pytest.raises(RuntimeError, match='causal_trajectory_output'):
        mapping.run(log, ODOMETRY_PARAMS, {**BACKEND_PARAMS, 'live_joint_registration': True},
                    tmp_path / 'out')


def test_a_realtime_replay_runs_the_backend_loop_search_on_a_worker(tmp_path: Path) -> None:
    # The flag reaches the backend for this live run only; the store would keep the plain
    # parameters (the session's _backend_params).
    log = tmp_path / 'log'
    _write_log(log)
    session = live.Session(ODOMETRY_PARAMS, BACKEND_PARAMS, tmp_path / 'live',
                           background_search=True)
    assert 'background_loop_search' not in session._backend_params
    with SensorLog(log) as sensor_log:
        for record in sensor_log.records([session.lidar_topic, session.imu_topic]):
            if record.topic == session.imu_topic:
                session.add_imu(record.message)
            else:
                session.add_lidar(record.message)
    assert session.finish()['live_poses'] > 0


def _feed(session: live.Session, log: Path, realtime: bool = False) -> None:
    start = None
    with SensorLog(log) as sensor_log:
        for record in sensor_log.records([session.lidar_topic, session.imu_topic]):
            if realtime:
                start = start or time.monotonic() - record.log_time_ns * 1e-9
                time.sleep(max(0., start + record.log_time_ns * 1e-9 - time.monotonic()))
            if record.topic == session.imu_topic:
                session.add_imu(record.message)
            else:
                session.add_lidar(record.message)


def test_spilling_submap_clouds_keeps_every_output(tmp_path: Path) -> None:
    # Edge memory (docs/roadmap/edge-lifelong-2026-12.md): neither option may change a result.
    log = tmp_path / 'log'
    _write_log(log)
    spill = tmp_path / 'clouds.spill'
    lines: list[str] = []
    mapping.run(log, ODOMETRY_PARAMS, BACKEND_PARAMS, tmp_path / 'ram')
    for name, extra in (('inline', {}), ('worker', {'background_loop_search': True})):
        session = live.Session(
            ODOMETRY_PARAMS, {**BACKEND_PARAMS, **extra, 'submap_cloud_spill_path': str(spill),
                              'heap_trim_interval_submaps': 2},
            tmp_path / name, log=lambda level, text: lines.append(text))
        assert not spill.exists()  # unlinked as soon as it is open
        _feed(session, log)
        session.finish()
        for output in ('trajectory_raw.tum', 'trajectory_optimized.tum', 'loop_edges.csv',
                       'map.pcd'):
            assert ((tmp_path / name / output).read_bytes()
                    == (tmp_path / 'ram' / output).read_bytes()), (name, output)
    spilled = [line for line in lines if 'Submap clouds spilled' in line]
    assert len(spilled) == 2 and not any(line.endswith(': 0.0 MiB') for line in spilled), spilled


def test_the_spill_file_never_replaces_an_existing_file(tmp_path: Path) -> None:
    precious = tmp_path / 'my.bag'
    precious.write_bytes(b'data')
    with pytest.raises(RuntimeError, match='submap_cloud_spill_path'):
        live.Session(ODOMETRY_PARAMS,
                     {**BACKEND_PARAMS, 'submap_cloud_spill_path': str(precious)},
                     tmp_path / 'live')
    assert precious.read_bytes() == b'data'


def test_a_session_can_drop_its_pose_history(tmp_path: Path) -> None:
    log = tmp_path / 'log'
    _write_log(log)
    poses: list[dict] = []
    session = live.Session(ODOMETRY_PARAMS, BACKEND_PARAMS, tmp_path / 'live',
                           on_pose=poses.append, keep_poses=False)
    _feed(session, log)
    assert session.poses == [poses[0], poses[-1]]
    assert session.finish()['live_poses'] == len(poses) > 2
    with pytest.raises(ValueError, match='keep_poses'):
        live.Session(ODOMETRY_PARAMS, BACKEND_PARAMS, tmp_path / 'other',
                     store=tmp_path / 'store', keep_poses=False)


def test_pose_log_reads_like_the_poses_it_was_given() -> None:
    first = {'stamp_sec': 1700000000.1, 'odometry': [.1, 2., 3., 0., 0., 0., 1.],
             'map': [1., 2., 3., 0., 0., 1., 0.], 'new_submap': True, 'submaps': 1,
             'corrections_applied': 0}
    second = {**first, 'stamp_sec': 1700000000.2, 'new_submap': False,
              'store_pose': [4., 5., 6., 0., 1., 0., 0.], 'store_frame': 'session 0000'}
    log = live.PoseLog()
    assert not log
    log.append(first)
    log.append(second)
    assert log == [first, second] and log[-1] == second and log[:1] == [first]
    assert [type(log[0][k]) for k in ('new_submap', 'submaps')] == [bool, int]
    assert log.table('map').shape == (2, 8)
    np.testing.assert_array_equal(log.table('store_pose'),
                                  [[1700000000.2, 4., 5., 6., 0., 1., 0., 0.]])
    log.replace_last(first)
    assert log == [first, first]
    with pytest.raises(IndexError):
        log[2]


@pytest.mark.parametrize('disk', ['works', 'is full', 'fills up', 'is missing'])
def test_pose_log_in_a_file_reads_like_one_in_memory(
        tmp_path: Path, monkeypatch: pytest.MonkeyPatch, disk: str) -> None:
    monkeypatch.setattr(live.PoseLog, '_BLOCK', 4)
    memory = live.PoseLog()
    log = live.PoseLog(tmp_path / 'none' if disk == 'is missing' else tmp_path)
    if disk in ('is full', 'fills up'):
        file, writes = log._file, []

        class Full:
            def seek(self, at):
                return file.seek(at)

            def read(self, size):
                return file.read(size)

            def write(self, data):
                writes.append(len(data))
                if disk == 'is full' or len(writes) == 2:
                    raise OSError('No space left on device')
                # A disk may also take only a part.
                return file.write(data if len(writes) != 3 else data[:100])

        log._file = Full()
    for i in range(23):
        pose = {'stamp_sec': 1700000000. + i, 'odometry': [i + .1, 2., 3., 0., 0., 0., 1.],
                'map': [1., i + .2, 3., 0., 0., 1., 0.], 'new_submap': i % 3 == 0, 'submaps': i,
                'corrections_applied': i // 2}
        if i >= 6:
            pose.update(store_pose=[4., 5., i + .3, 0., 1., 0., 0.], store_frame='session 0000')
        for poses in (memory, log):
            poses.append(pose)
            assert poses[-1] == pose and len(poses) == i + 1
        if i % 10 == 9:
            log.flush()  # a session may go on after it
    log.flush()
    in_memory = sum(block is not None for block in log._blocks)
    assert (len(log._blocks), in_memory) == {
        'works': (5, 0), 'is full': (5, 5), 'fills up': (5, 2), 'is missing': (0, 0)}[disk]
    assert log == memory and log[3:9] == memory[3:9]
    assert [log[i] for i in range(-23, 23)] == [memory[i] for i in range(-23, 23)]
    for name in ('odometry', 'map', 'store_pose'):
        np.testing.assert_array_equal(log.table(name), memory.table(name))
    with pytest.raises(IndexError):
        log[23]
    assert not list(tmp_path.iterdir())  # the file has no name


def test_a_session_keeps_its_poses_in_a_file_with_spill_clouds(
        tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setattr(live.PoseLog, '_BLOCK', 8)
    log = tmp_path / 'log'
    _write_log(log)
    written = []
    for spill in (False, True):
        poses: list[dict] = []
        out = tmp_path / str(spill)
        session = live.Session(ODOMETRY_PARAMS, BACKEND_PARAMS, out, on_pose=poses.append,
                               store=tmp_path / f'store_{spill}', spill_clouds=spill)
        _feed(session, log)
        assert (out / 'odometry_tum.txt').exists() == spill  # RKO-LIO's poses, block by block
        summary = session.finish()
        assert (len(session.poses._blocks) > 0) == spill and not any(session.poses._blocks)
        assert session.poses == poses and summary['live_poses'] == len(poses)
        live.write_trajectories(session, summary)
        written.append([(out / name).read_bytes()
                        for name in ('trajectory_live.tum', 'odometry_tum.txt')])
    assert written[0] == written[1]


DROP_PARAMS = {'drop_covered_submaps': True, 'drop_covered_window': 5, 'distance_loop_closure': -1.0}


@pytest.mark.parametrize('background', [False, True])
def test_a_place_driven_again_is_kept_once(tmp_path: Path, background: bool) -> None:
    # Edge memory (docs/roadmap/edge-lifelong-2026-12.md): the log stands still in one room, so
    # every submap out of the window shows what the first one shows.
    from lidarslam.store import Store
    log = tmp_path / 'log'
    _write_log(log)
    lines: list[str] = []
    session = live.Session(ODOMETRY_PARAMS, {**BACKEND_PARAMS, **DROP_PARAMS}, tmp_path / 'live',
                           log=lambda level, text: lines.append(text), store=tmp_path / 'store',
                           background_search=background, spill_clouds=True)
    # A background search covers what it had time for: feed it at the rate of a robot.
    _feed(session, log, realtime=background)
    summary = session.finish()
    kept = Store.open(tmp_path / 'store').sessions[0]['submaps']
    poses = summary['live_poses']
    assert any('Covered submaps' in line for line in lines), lines
    assert kept < poses
    # Every submap still has its pose; what is stored is numbered by what was kept.
    for name in ('trajectory_raw.tum', 'trajectory_optimized.tum'):
        rows = np.loadtxt(tmp_path / 'live' / name)
        assert len(rows) == poses and (np.diff(rows[:, 0]) > 0).all()
    assert np.abs(rows[:, 1:4]).max() < 0.1
    directory = Store.open(tmp_path / 'store').session_dir(summary['store_session'])
    with np.load(directory / 'keyframe_windows.npz') as windows:
        assert {int(name) for name in windows.files} <= set(range(kept))
        assert len(windows.files) > 0


def test_compact_windows_hold_the_same_points(tmp_path: Path) -> None:
    rng = np.random.default_rng(1)
    for points in (rng.uniform(-40, 40, (5000, 3)), np.array([[40., -40., 0.], [-40., 40., 0.]]),
                   np.zeros((1, 3))):
        packed = relocalization.pack_window(points.astype('f4'))
        assert packed.dtype == np.uint8
        unpacked = relocalization.unpack_window(packed)
        assert unpacked.dtype == np.float32 and unpacked.flags.c_contiguous
        assert np.abs(unpacked - points).max() <= relocalization.WINDOW_STEP_M / 2 + 1e-5
    for points in (np.zeros((0, 3), 'f4'), np.full((2, 3), 1700., 'f4'),
                   np.full((2, 3), np.nan, 'f4')):
        assert relocalization.unpack_window(relocalization.pack_window(points)) is points

    floor = np.c_[rng.uniform(-40, 40, (20000, 2)), np.full(20000, -1.02)].astype('f4')
    unpacked = relocalization.unpack_window(relocalization.pack_window(floor))
    assert abs(unpacked[:, 2].mean() + 1.02) < 1e-3  # a floor keeps its height
    # As the first version wrote them: 1.25 mm steps, no header.
    steps = np.array([[8, -16, 24], [800, 1600, -32000]], '<i2')
    differences = np.diff(steps, axis=0, prepend=np.zeros((1, 3), '<i2')).T.copy()
    data = differences.view(np.uint8).reshape(3, -1, 2).transpose(0, 2, 1).tobytes()
    np.testing.assert_allclose(
        relocalization.unpack_window(np.frombuffer(zlib.compress(data), np.uint8)),
        steps * .00125, rtol=1e-6)

    log = tmp_path / 'log'
    _write_log(log)
    stored, sizes = [], []
    for compact in (False, True):
        path = tmp_path / f'store{compact}'
        first = live.Session(ODOMETRY_PARAMS, BACKEND_PARAMS, tmp_path / f'a{compact}',
                             store=path, compact_windows=compact)
        _feed(first, log)
        first.finish()
        second = live.Session(ODOMETRY_PARAMS, BACKEND_PARAMS, tmp_path / f'b{compact}',
                              store=path, compact_windows=compact,
                              initial_pose=[.05, 0, 0, 0, 0, 0, 1])
        _feed(second, log)
        assert second.anchored
        archive = live.Store.open(path).session_dir('0000') / 'keyframe_windows.npz'
        sizes.append(archive.stat().st_size)
        with np.load(archive) as windows:
            stored.append({name: relocalization.unpack_window(windows[name])
                           for name in windows.files})
    assert stored[0].keys() == stored[1].keys() and len(stored[0]) > 0
    for name, points in stored[0].items():
        assert np.abs(points - stored[1][name]).max() <= relocalization.WINDOW_STEP_M / 2 + 1e-5
    assert sizes[1] < 0.4 * sizes[0]


def test_renumbered_windows_are_copied_as_they_are(tmp_path: Path) -> None:
    windows = {str(i): np.full((i + 1, 3), i, 'f4') for i in (0, 2, 3, 5)}
    np.savez_compressed(tmp_path / 'a.npz', **windows)
    np.savez(tmp_path / 'b.npz', **windows)
    for name in ('a', 'b'):
        with (tmp_path / f'{name}2.npz').open('wb') as target:
            relocalization.renumber_windows(tmp_path / f'{name}.npz', target, [1, 2, 5])
        with zipfile.ZipFile(tmp_path / f'{name}2.npz') as archive:
            assert archive.testzip() is None
        with np.load(tmp_path / f'{name}2.npz') as copied:
            assert sorted(copied.files) == ['1', '2']
            np.testing.assert_array_equal(copied['1'], windows['2'])
            np.testing.assert_array_equal(copied['2'], windows['5'])


def test_each_place_keeps_the_windows_of_the_latest_sessions(tmp_path: Path) -> None:
    log = tmp_path / 'log'
    _write_log(log)
    path = tmp_path / 'store'
    windows, dropped = [], []
    for i in range(4):
        start = {'initial_pose': [.05, 0, 0, 0, 0, 0, 1]} if i else {}
        session = live.Session(ODOMETRY_PARAMS, BACKEND_PARAMS, tmp_path / f'run{i}', store=path,
                               window_sessions=2, compact_windows=True, **start)
        _feed(session, log)
        assert session.anchored or not i
        dropped.append(session.finish().get('store_dropped_windows', 0))
        store = live.Store.open(path)
        windows.append([])
        for entry in store.sessions:
            with np.load(store.session_dir(entry['id']) / 'keyframe_windows.npz') as archive:
                windows[-1].append({name: archive[name] for name in archive.files})
    counts = [[len(session) for session in stored] for stored in windows]
    full = counts[0][0]
    # The same place every time: the two latest runs keep theirs, in one piece.
    assert full > 1 and counts == [[full], [full] * 2, [0, full, full], [0, 0, full, full]]
    assert dropped == [0, 0, full, full]
    for name, points in windows[0][0].items():
        np.testing.assert_array_equal(windows[1][0][name], points)
    assert all(entry['submaps'] >= full for entry in store.sessions)
    # Where a run lost its windows it is not searched: its own clouds do not stand in for them.
    thinned = store.session_dir(store.sessions[0]['id'])
    rng = np.random.default_rng(2)
    for shared in (False, True):
        for directory in (thinned, store.session_dir(store.sessions[3]['id'])):
            search = relocalization.StartupRelocalization(
                [(str(directory), np.eye(4))], [0, 0, 0, 0, 0, 0, 1],
                shared_surfaces=shared)
            ranked = search.matcher.rank_anywhere(rng.uniform(-9, 9, (2000, 3)).astype('f4'), 999)
            assert len(ranked) == (0 if directory == thinned else full)
    # A place only the first run saw keeps its windows.
    aligned = [(store.session_dir(entry['id']), np.eye(4)) for entry in store.sessions[2:]]
    poses = height_check.submap_poses(*zip(*aligned))[1]
    poses[:, 0, 3] += 100.
    np.save(aligned[1][0] / 'store_submap_poses.npy', poses)
    assert relocalization.thin_windows(aligned, 1) == 0
    poses[:, 0, 3] -= 100.
    np.save(aligned[1][0] / 'store_submap_poses.npy', poses)
    assert relocalization.thin_windows(aligned, 1) == full
    with pytest.raises(ValueError, match='window_sessions'):
        live.Session(ODOMETRY_PARAMS, BACKEND_PARAMS, tmp_path / 'x', window_sessions=-1)


def test_covered_submaps_stay_where_every_submap_is_needed(tmp_path: Path) -> None:
    with pytest.raises(ValueError, match='drop_covered'):
        live.Session(ODOMETRY_PARAMS, BACKEND_PARAMS, tmp_path / 'live', store=tmp_path / 'store',
                     drop_covered=True, filter_new_points=True)
    with pytest.raises(RuntimeError, match='drop_covered_submaps'):
        live.Session(ODOMETRY_PARAMS, {**BACKEND_PARAMS, 'use_gnss': True}, tmp_path / 'live',
                     drop_covered=True)


def _store_with_a_session(tmp_path: Path) -> tuple[Path, Path]:
    log = tmp_path / 'log'
    _write_log(log)
    live.replay(log, ODOMETRY_PARAMS, BACKEND_PARAMS, tmp_path / 'base', store=tmp_path / 'store')
    return log, tmp_path / 'store'


def _second_session(log: Path, store: Path, out: Path) -> dict:
    session = live.Session(ODOMETRY_PARAMS, BACKEND_PARAMS, out, store=store,
                           initial_pose=[0.05, 0, 0, 0, 0, 0, 1], drop_stored=True)
    _feed(session, log)
    summary = session.finish()
    live.write_trajectories(session, summary)
    return summary


def test_a_session_that_shows_nothing_new_is_not_added(tmp_path: Path) -> None:
    from lidarslam.store import Store
    log, path = _store_with_a_session(tmp_path)
    before = (path / 'store.json').read_bytes()
    summary = _second_session(log, path, tmp_path / 'update')
    assert 'store_session' not in summary and 'store_refused' not in summary
    assert summary['store_nothing_new']
    assert summary['store_cover']['new_submaps'] == 0
    assert summary['store_cover']['driven_submaps'] > 0
    assert (path / 'store.json').read_bytes() == before
    assert [p.name for p in (path / 'sessions').iterdir()] == ['0000']
    assert len(Store.open(path).sessions) == 1


def test_only_the_new_submaps_of_a_session_are_added(tmp_path: Path, monkeypatch) -> None:
    from lidarslam import height_check, stored_cover
    from lidarslam.relocalization import tracked_poses
    from lidarslam.store import Store
    log, path = _store_with_a_session(tmp_path)

    # Submaps 1 and 3 show something new, and the session is lowered by a height profile.
    monkeypatch.setattr(height_check, 'fit_profile', lambda reference, update, ground=None: {
        'knots': 1, 'compared_submaps': len(update), 'max_abs_offset_m': .2,
        'p95_abs_dz_before_m': .2, 'p95_abs_dz_after_m': 0.,
        'offsets': np.full(len(update), .2)})
    monkeypatch.setattr(height_check, 'MIN_COMPARED', 10 ** 6)
    monkeypatch.setattr(height_check, 'SHORT_OVERLAP', 0)
    written = {}
    real = stored_cover.coverage

    def coverage(store, directory, transform, params=None, removed=None):
        rows = real(store, directory, transform, params, removed)
        assert (rows[:, 0] > 0).all()
        rows[:, 3] = 1
        rows[[1, 3], 3] = 0
        with np.load(Path(directory) / 'keyframe_windows.npz') as windows:
            written['windows'] = {name: windows[name] for name in windows.files}
        written['poses'] = tracked_poses(directory)
        return rows

    monkeypatch.setattr(stored_cover, 'coverage', coverage)
    summary = _second_session(log, path, tmp_path / 'update')
    store = Store.open(path)
    entry = store.sessions[1]
    assert entry['submaps'] == 2 and entry['driven_submaps'] == len(written['poses'])
    directory = store.session_dir('0001')
    np.testing.assert_array_equal(tracked_poses(directory), written['poses'][[1, 3]])
    with np.load(directory / 'keyframe_windows.npz') as windows:
        for new, old in ((0, 1), (1, 3)):
            assert (str(new) in windows.files) == (str(old) in written['windows'])
            if str(new) in windows.files:
                np.testing.assert_array_equal(windows[str(new)], written['windows'][str(old)])
    points = store.points()
    assert set(points['submap'][points['session'] == 1]) == {0, 1}
    assert (path / 'export').is_dir()
    # Every pose of the drive is still placed as the whole session was, 0.2 m lower.
    rows = np.loadtxt(tmp_path / 'update' / 'trajectory_committed.tum')
    assert len(rows) == summary['live_poses']
    rigid = np.asarray(entry['store_from_session'])[2, 3]
    assert np.abs(rows[:, 3] - (rigid - .2)).max() < .1


def test_points_an_edit_removed_cover_nothing(tmp_path: Path) -> None:
    from lidarslam import _core
    from lidarslam.store import Store
    _, path = _store_with_a_session(tmp_path)
    directory = str(Store.open(path).session_dir('0000'))
    covered = _core.store_coverage([directory], directory, np.eye(4))
    assert covered[:, 3].all() and not covered[:, 1].any()
    voxels = np.unique(Store.open(path).points()['voxel'], axis=0).tolist()
    # Everything edited away: nothing is left to cover, nor to be covered.
    gone = _core.store_coverage([directory], directory, np.eye(4), edit_remove=voxels)
    assert not gone[:, 0].any() and not gone[:, 3].any()
    # Removed by change evidence in the stored session only: the new session shows it again.
    masks = [{i: {tuple(v) for v in np.unique(
        np.floor(_submap_points(directory, i) / 0.15).astype(int), axis=0).tolist()}
        for i in range(len(covered))}]
    shown = _core.store_coverage([directory], directory, np.eye(4), removed=masks)
    assert (shown[:, 1] == shown[:, 0]).all() and not shown[:, 3].any()


def test_a_session_with_nothing_new_still_takes_things_out_of_the_map(
        tmp_path: Path, monkeypatch) -> None:
    from lidarslam.map_changes import EVIDENCE_FILE, MapChanges, RecentScans, removal_masks
    from lidarslam.store import Store
    log, path = _store_with_a_session(tmp_path)
    before = Store.open(path).points()
    # What the scans say: one voxel of stored submap 0 is gone, another is still there.
    voxels = np.unique(np.floor(_submap_points(str(path / 'sessions' / '0000'), 0) / .15 + 1e-6)
                       .astype(int), axis=0)
    gone, there = voxels[0].tolist(), voxels[-1].tolist()
    decisions = [[0, 0, *gone, 0, 9, 1, 2], [0, 0, *there, 5, 0, 0, 1]]
    traced = []
    real = MapChanges.trace_recent

    def trace_recent(self, anchored, placed, directory=None):
        assert len(anchored) == len(placed) > 0 and (Path(directory) / 'submaps.bin').is_file()
        self.recent.flush()
        traced.append(len(list(self.recent.directory.glob('*.npy'))))
        moving = real(self, anchored, placed, directory)
        assert not self.recent.directory.exists()
        return moving

    monkeypatch.setattr(MapChanges, 'trace_recent', trace_recent)

    def changed_rows(self, directory, placed, masks, references):
        real_rows(self, directory, placed, masks, references)
        rows = [r for r in decisions if r[8] and
                (r[8] == 2) != (tuple(r[2:5]) in masks[0].get(r[1], ()))]
        return np.array(rows, dtype=np.int64).reshape(-1, 9)

    real_rows = MapChanges.changed_rows
    monkeypatch.setattr(MapChanges, 'changed_rows', changed_rows)

    def update(name):
        session = live.Session(ODOMETRY_PARAMS, BACKEND_PARAMS, tmp_path / name, store=path,
                               initial_pose=[0.05, 0, 0, 0, 0, 0, 1], drop_stored=True,
                               drop_covered=True, detect_changes=True,
                               drop_moving=True)
        _feed(session, log)
        return session.finish()

    summary = update('first')
    assert traced[0] > 0
    assert summary['store_removed_voxels'] == 1 and summary['store_restored_voxels'] == 0
    assert summary['store_moving_voxels'] >= 0
    store = Store.open(path)
    entry = store.sessions[1]
    assert entry['map_change_evidence'] and 1 <= entry['submaps'] < entry['driven_submaps']
    with np.load(store.session_dir('0001') / EVIDENCE_FILE) as saved:  # only what changes the map
        assert saved['rows'].tolist() == decisions[:1]
    assert removal_masks(store, store.sessions)[0] == {0: {tuple(gone)}}
    points = store.points()
    assert ((points['state'] == 1).sum() ==
            len(before['xyz']) - (points['state'][points['session'] == 0] == 0).sum() > 0)

    # Said again it changes nothing, so there is nothing to add.
    summary = update('second')
    assert summary['store_nothing_new'] and 'store_removed_voxels' not in summary
    assert len(Store.open(path).sessions) == 2
    # Seen again, it is back.
    decisions[0][-1] = 1
    assert update('third')['store_restored_voxels'] == 1
    store = Store.open(path)
    assert not any(removal_masks(store, store.sessions)[0].values())

    scans = RecentScans(tmp_path / 'scans')
    for i in range(20):
        pose = np.eye(4)
        pose[0, 3] = 5. * (i % 2)
        scans.add(pose, np.full((3, 3), float(i)))
    scans.flush()
    assert len(list((tmp_path / 'scans').iterdir())) == 8
    assert [points[0, 0] for _, _, points in scans.take()] == list(range(12, 20))
    scans.close()
    assert not (tmp_path / 'scans').exists()


def test_a_disk_that_waits_does_not_stop_the_scans(tmp_path: Path, monkeypatch) -> None:
    from lidarslam.disk_writer import DiskWriter
    from lidarslam.map_changes import RecentScans
    from lidarslam.relocalization import KeyframeWindows
    disk = threading.Event()
    real_run = DiskWriter._run

    def run(self):
        assert disk.wait(60)
        real_run(self)

    monkeypatch.setattr(DiskWriter, '_run', run)
    # Both return although nothing can be written yet: on one thread this test would not end.
    scans = RecentScans(tmp_path / 'scans')
    points = np.zeros((3, 3))
    for i in range(6):
        points[:] = i  # the caller may reuse its array
        scans.add(np.eye(4), points)
    windows = KeyframeWindows([0, 0, 0, 0, 0, 0, 1], tmp_path, compact=True)
    identity = [0, 0, 0, 0, 0, 0, 1]
    for i in range(4):
        windows.add_scan({'deskewed_scan': np.eye(3) + i, 'time_ns': i * 10**9, 'pose': identity})
        windows.add_keyframe({'odometry': identity, 'map': identity, 'submaps': i + 1,
                              'stamp_sec': float(i)})
    assert [window[0] for window in windows.advance(float('inf'))] == [0, 1, 2, 3]
    assert not list((tmp_path / 'scans').iterdir())
    disk.set()
    assert [kept[0, 0] for _, _, kept in scans.take()] == [2, 3, 4, 5]
    scans.close()
    windows.write(tmp_path)
    with zipfile.ZipFile(tmp_path / 'keyframe_windows.npz') as archive:
        assert archive.namelist() == ['0.npy', '1.npy', '2.npy', '3.npy']


def test_a_failed_disk_write_is_reported(tmp_path: Path) -> None:
    from lidarslam.disk_writer import DiskWriter

    def full():
        raise OSError('disk full')

    writer = DiskWriter()
    done = []
    writer.post(full)
    with pytest.raises(OSError, match='disk full'):
        writer.flush()
    writer.post(done.append, 1)
    writer.flush()
    assert done == [1]


def test_what_a_session_shows_again_decides_what_leaves_the_map(tmp_path: Path) -> None:
    from lidarslam import _core
    from lidarslam.height_check import submap_poses
    log, path = _store_with_a_session(tmp_path)
    directory = str(path / 'sessions' / '0000')
    poses = np.asarray(submap_poses([directory], [np.eye(4)])[0]).reshape(-1, 4, 4)
    evidence = _core.MapChangeEvidence([directory], [list(poses)])
    assert evidence.changed_rows(directory, list(poses), [{}]) == []
    # Scans that look through a wall from two places.
    yz = np.arange(-.95, 1.05, .15) + .025
    rays = np.array([[7., y, z] for y in yz for z in yz], dtype='f4')
    for frame in range(6):
        evidence.observe([.75 * (frame % 2), 0., 0.], rays)
    # The session shows the wall itself, also 5 cm off: it stays. Shown nowhere near, it goes.
    near = poses.copy()
    near[:, 0, 3] += .05
    assert evidence.changed_rows(directory, list(near), [{}]) == []
    evidence = _core.MapChangeEvidence([directory], [list(poses)])
    for frame in range(6):
        evidence.observe([.75 * (frame % 2), 0., 0.], rays)
    away = poses.copy()
    away[:, 2, 3] += 100.
    gone = evidence.changed_rows(directory, list(away), [{}])
    assert gone and all(row[8] == 2 and row[6] >= 4 * max(1, row[5]) for row in gone)
    # What the rays pass in a flat strip only, as above a floor, stays.
    flat = _core.MapChangeEvidence([directory], [list(poses)])
    for frame in range(6):
        flat.observe([.75 * (frame % 2), 0., 0.], rays[np.abs(rays[:, 2]) < .1])
    assert (flat.rows()[:, 6] >= 4).any()
    assert flat.changed_rows(directory, list(away), [{}]) == []
    # Already out of the map: nothing changes. Shown again: back.
    masks = {}
    for row in gone:
        masks.setdefault(row[1], set()).add(tuple(row[2:5]))
    assert evidence.changed_rows(directory, list(away), [masks]) == []
    evidence = _core.MapChangeEvidence([directory], [list(poses)])
    back = evidence.changed_rows(directory, list(near), [masks])
    assert [row[:5] for row in back] == [row[:5] for row in gone]
    assert all(row[8] == 1 for row in back)
    with pytest.raises(ValueError, match='one pose per submap'):
        evidence.changed_rows(directory, list(poses[:1]), [{}])


def test_evidence_kept_on_disk_decides_as_evidence_in_memory(tmp_path: Path) -> None:
    from lidarslam import _core
    from lidarslam.height_check import submap_poses
    log, path = _store_with_a_session(tmp_path)
    directory = str(path / 'sessions' / '0000')
    poses = np.asarray(submap_poses([directory], [np.eye(4)])[0]).reshape(-1, 4, 4)
    away = poses.copy()
    away[:, 0, 3] += .4
    points = np.concatenate([_submap_points(directory, i) @ poses[i][:3, :3].T + poses[i][:3, 3]
                             for i in range(len(poses))])
    rng = np.random.default_rng(0)
    scans = [(np.array([.75 * (i % 2), .1 * i, 0.]),
              (points[rng.permutation(len(points))[:300]] * rng.uniform(.8, 1.6, (300, 1))
               ).astype('f4')) for i in range(12)]
    masks = [{0: {tuple(v) for v in np.floor(_submap_points(directory, 0)[::7] / .15)
                  .astype(int).tolist()}}]
    for columns in (10 ** 6, 200, 1):
        memory = _core.MapChangeEvidence([directory] * 2, [list(poses), list(away)])
        spill = tmp_path / 'scans.voxels'
        disk = _core.SpilledMapChangeEvidence([directory] * 2, [list(poses), list(away)],
                                              str(spill), columns)
        for origin, rays in scans:
            memory.observe(origin, rays)
            disk.observe(origin, rays)
        expected = memory.changed_rows(directory, list(away), [*masks, {}])
        assert {row[8] for row in expected} == {1, 2}
        rows = disk.changed_rows(directory, list(away), [*masks, {}])
        assert rows.dtype == np.int32 and rows.tolist() == expected
        # The masks of a whole store, of which the references are some.
        rows = disk.changed_rows(directory, list(away), [{}, {0: {(0, 0, 0)}}, *masks], [2, 0])
        assert rows.tolist() == expected
        assert spill.is_file()
        del disk
        assert not spill.exists()


def _hall(person_x: float, sensor: np.ndarray, rng) -> np.ndarray:
    """What a sensor sees of a wall at y = 4, the floor and a person (a post) at y = 2."""
    wall = rng.uniform([-16, 4, 0], [16, 4, 2.4], (8000, 3))
    floor = rng.uniform([-16, -3, 0], [16, 3.9, 0], (20000, 3))
    points = np.concatenate([wall, floor])
    person = rng.uniform([person_x - .2, 2, 0], [person_x + .2, 2, 1.7], (300, 3))
    # What the person hides from the sensor is not seen.
    ray = points - sensor
    at = np.divide(2. - sensor[1], ray[:, 1], out=np.full(len(ray), np.inf), where=ray[:, 1] > 0)
    across = sensor[None] + at[:, None].clip(0, 2) * ray
    hidden = (at < 1) & (np.abs(across[:, 0] - person_x) < .25) & (across[:, 2] < 1.7)
    return np.concatenate([points[~hidden], person])


def _write_submaps(directory: Path, scans: list[np.ndarray], poses: np.ndarray) -> None:
    """A stored session's submaps.bin with these scans, uncompressed."""
    def text(data: bytes) -> bytes:
        return struct.pack('<Q', len(data)) + data

    out = [b'LSSUBMAP', struct.pack('<IBddQQ', 1, 0, 0., 0., 0, len(scans))]
    for i, (scan, pose) in enumerate(zip(scans, poses)):
        row = np.asarray(pose, dtype='<f8')[:3].tobytes()
        out += [struct.pack('<d', i), row, row, struct.pack('<iI', i, 0), text(b'base_link'),
                struct.pack('<III', 1, len(scan), 3)]
        for k, name in enumerate((b'x', b'y', b'z')):
            out.append(text(name) + struct.pack('<IBI', 4 * k, 7, 1))
        out += [struct.pack('<BIIBd', 0, 12, 12 * len(scan), 1, 0.), text(b''),
                text(scan.astype('<f4').tobytes())]
    directory.mkdir()
    (directory / 'submaps.bin').write_bytes(b''.join(out))


def test_what_moved_leaves_the_written_session(tmp_path: Path) -> None:
    from lidarslam import _core
    from lidarslam.map_changes import MapChanges
    _, path = _store_with_a_session(tmp_path)
    directory = path / 'sessions' / '0000'
    count = len(_core.store_submap_poses([str(directory)])[0])
    before = [_submap_points(str(directory), i) for i in range(count)]
    # Without rows the points stay as they are, in the same order.
    _core.drop_stored_voxels(str(directory), np.zeros((0, 4), dtype=np.int32))
    for i in range(count):
        np.testing.assert_array_equal(_submap_points(str(directory), i), before[i])
    # The voxels that are given go, from their own submap only.
    voxels = np.unique(np.floor(before[1] / .15 + 1e-6).astype(np.int32), axis=0)[::5]
    _core.drop_stored_voxels(str(directory), np.insert(voxels, 0, 1, axis=1))
    after = _submap_points(str(directory), 1)
    assert 0 < len(after) < len(before[1])
    np.testing.assert_array_equal(_submap_points(str(directory), 0), before[0])
    left = {tuple(p) for p in after.round(4).tolist()}
    assert left <= {tuple(p) for p in before[1].round(4).tolist()}
    with pytest.raises(RuntimeError, match='does not have'):
        _core.drop_stored_voxels(str(directory), np.array([[count, 0, 0, 0]], dtype=np.int32))

    # A person walks past while the robot drives along the hall; the scans are its submaps.
    sensors = [np.array([-3. + .8 * i, 0., .5]) for i in range(8)]
    rng = np.random.default_rng(0)
    scans = [_hall(-4. + i, sensor, rng) for i, sensor in enumerate(sensors)]
    changes = MapChanges([str(directory)], [list(np.eye(4)[None].repeat(count, 0))],
                         np.eye(4), recent_dir=tmp_path / 'recent')
    from lidarslam.relocalization import pose_matrix
    placed = np.array([pose_matrix([*s, 0, 0, 0, 1]) for s in sensors])
    for pose, scan in zip(placed, scans):
        changes.recent.add(pose, scan - pose[:3, 3])
    written = tmp_path / 'written'
    _write_submaps(written, [scan - s for s, scan in zip(sensors, scans)], placed)
    gone = changes.trace_recent(placed, placed, written)
    assert not (tmp_path / 'recent').exists() and not (tmp_path / 'recent.own').exists()
    _core.drop_stored_voxels(str(written), gone)
    for i, (sensor, scan) in enumerate(zip(sensors, scans)):
        points = _submap_points(str(written), i) + sensor
        person = (np.abs(points[:, 1] - 2.) < .05) & (points[:, 2] > .3)
        assert not person.any()
        assert (np.abs(points[:, 1] - 4.) < .05).sum() > .98 * (scan[:, 1] == 4.).sum()
        assert (points[:, 2] < .02).sum() > .9 * (scan[:, 2] == 0.).sum()


def test_what_moved_leaves_the_session_that_starts_a_store(tmp_path: Path) -> None:
    from lidarslam import _core
    from lidarslam.map_changes import FirstSessionScans
    from lidarslam.relocalization import pose_matrix
    sensors = [np.array([-3. + .8 * i, 0., .5]) for i in range(8)]
    rng = np.random.default_rng(0)
    scans = [_hall(-4. + i, sensor, rng) for i, sensor in enumerate(sensors)]
    placed = np.array([pose_matrix([*s, 0, 0, 0, 1]) for s in sensors])
    written = tmp_path / 'written'
    _write_submaps(written, [scan - s for s, scan in zip(sensors, scans)], placed)
    # While driving, the poses had drifted; the finished session has them where they belong.
    kept = FirstSessionScans(np.eye(4), tmp_path / 'scans')
    for i, (s, scan) in enumerate(zip(sensors, scans)):
        live_pose = [s[0] * 1.2, s[1] + .1 * i, s[2], 0, 0, 0, 1]
        kept.observe({'new_submap': True, 'stamp_sec': float(i), 'map': live_pose}, scan - s)
        kept.observe({'new_submap': False, 'stamp_sec': i + .5, 'map': live_pose}, scan - s)

    def move(stamps, poses):
        assert stamps.tolist() == list(range(8)) and poses[1][1, 3] == pytest.approx(.1)
        return placed

    gone = kept.trace(written, placed, move)
    assert [p.name for p in tmp_path.iterdir()] == ['written']
    _core.drop_stored_voxels(str(written), gone)
    for i, (sensor, scan) in enumerate(zip(sensors, scans)):
        points = _submap_points(str(written), i) + sensor
        assert not ((np.abs(points[:, 1] - 2.) < .05) & (points[:, 2] > .3)).any()
        assert (np.abs(points[:, 1] - 4.) < .05).sum() > .98 * (scan[:, 1] == 4.).sum()

    # In a whole session.
    log = tmp_path / 'log'
    _write_log(log)
    session = live.Session(ODOMETRY_PARAMS, BACKEND_PARAMS, tmp_path / 'first',
                           store=tmp_path / 'store', detect_changes=True, drop_covered=True,
                           drop_moving=True)
    _feed(session, log)
    summary = session.finish()
    assert summary['store_session'] == '0000' and summary['store_moving_voxels'] >= 0
    assert not list((tmp_path / 'first').glob('change_scans*'))


def test_evidence_does_not_depend_on_how_far_apart_the_sessions_lie(tmp_path: Path) -> None:
    # Cells are looked up in a grid of bits, or in a hash table when the grid would be too large.
    from lidarslam import _core
    from lidarslam.height_check import submap_poses
    log, path = _store_with_a_session(tmp_path)
    directory = str(path / 'sessions' / '0000')
    poses = np.asarray(submap_poses([directory], [np.eye(4)])[0]).reshape(-1, 4, 4)
    points = np.concatenate([_submap_points(directory, i) @ poses[i][:3, :3].T + poses[i][:3, 3]
                             for i in range(len(poses))])
    away = poses.copy()
    away[:, :3, 3] += 9e4
    near = _core.MapChangeEvidence([directory], [list(poses)])
    apart = _core.MapChangeEvidence([directory] * 2, [list(poses), list(away)])
    rng = np.random.default_rng(0)
    for i in range(8):
        rays = points[rng.permutation(len(points))[:300]] * rng.uniform(.8, 1.6, (300, 1))
        for evidence in (near, apart):
            evidence.observe(np.array([.75 * (i % 2), .1 * i, 0.]), rays.astype('f4'))
    rows = np.asarray(near.rows())
    assert (rows[:, 5] > 0).any() and (rows[:, 6] > 1).any()
    np.testing.assert_array_equal(np.asarray(apart.rows()), rows)


def test_removed_voxels_replay_decisions_in_order() -> None:
    from lidarslam import _core
    masks = _core.RemovedVoxels(3)
    rng = np.random.default_rng(1)
    expected = [{}, {}, {}]
    for _ in range(4):
        rows = np.zeros((500, 9), dtype=np.int64)
        rows[:, 0] = rng.integers(0, 2, 500)
        rows[:, 1] = rng.integers(0, 3, 500)
        rows[:, 2:5] = rng.integers(-3, 3, (500, 3))
        rows[:, 8] = rng.integers(0, 3, 500)
        masks.decide([2, 0], rows)
        for ref, submap, x, y, z, *_, decision in rows.tolist():
            if decision:
                voxels = expected[[2, 0][ref]].setdefault(submap, set())
                (voxels.add if decision == 2 else voxels.discard)((x, y, z))
    masks.suppress(1, np.array([[4, 1, 2, 3], [4, 1, 2, 3]]))
    expected[1] = {4: {(1, 2, 3)}}
    assert len(masks) == 3 and [masks[i] for i in range(3)] == expected
    assert masks.take([2, 1])[0] == expected[2] and masks[-1] == expected[2]
    assert _core.RemovedVoxels(expected)[0] == expected[0]
    assert [m for m in masks[1:]] == expected[1:]
    with pytest.raises(IndexError):
        masks[3]
    with pytest.raises(ValueError, match='9 values'):
        masks.decide([0], np.zeros((1, 4), dtype=np.int64))


def _submap_points(directory: str, index: int) -> np.ndarray:
    from lidarslam import _core
    pose = np.asarray(_core.store_submap_poses([directory])[0][index])
    points = _core.store_points([directory])
    xyz = points['xyz'][points['submap'] == index].astype(float)
    return (xyz - pose[:3, 3]) @ pose[:3, :3]


def test_drop_stored_needs_a_store_and_every_submap_elsewhere(tmp_path: Path) -> None:
    with pytest.raises(ValueError, match='requires a store'):
        live.Session(ODOMETRY_PARAMS, BACKEND_PARAMS, tmp_path / 'live', drop_stored=True)
    with pytest.raises(ValueError, match='drop_moving requires'):
        live.Session(ODOMETRY_PARAMS, BACKEND_PARAMS, tmp_path / 'live', store=tmp_path / 'store',
                     drop_stored=True, drop_moving=True)
    with pytest.raises(ValueError, match='drop_stored cannot'):
        live.Session(ODOMETRY_PARAMS, BACKEND_PARAMS, tmp_path / 'live', store=tmp_path / 'store',
                     drop_stored=True, assess_update=True)


def _cloud(stamp: float, points: np.ndarray, wide: bool = False):
    real, code = ('f8', 8) if wide else ('f4', 7)
    record = np.zeros(len(points), dtype=[('x', real), ('y', real), ('z', real), ('id', 'u4')])
    record['x'], record['y'], record['z'] = points.T
    record['id'] = np.arange(len(points))
    cloud = core.PackedCloud()
    cloud.header.stamp.sec = int(stamp)
    cloud.header.stamp.nanosec = round((stamp - int(stamp)) * 1e9)
    cloud.height, cloud.width = 1, len(points)
    cloud.fields = [core.PointField(name, record.dtype.fields[name][1], kind, 1)
                    for name, kind in (('x', code), ('y', code), ('z', code), ('id', 6))]
    cloud.point_step = record.dtype.itemsize
    cloud.row_step = cloud.point_step * len(points)
    cloud.data = record.tobytes()
    return cloud


@pytest.mark.parametrize('wide', [False, True])
def test_walking_filter_takes_somebody_out_of_the_scans(wide: bool) -> None:
    """A robot at 1 m/s, somebody 1.2 m behind it who keeps its pace, and a wall."""
    side = np.linspace(-.2, .2, 5)
    person = np.array([[x - 1.2, y, z] for x in side for y in side for z in (-.2, .2, .6, 1.)])
    # The LiDAR is mounted turned by 90 degrees, 0.1 m ahead of the base.
    turned = np.array([[0., 1., 0.], [-1., 0., 0.], [0., 0., 1.]])
    half = np.sqrt(.5)
    walking = core.WalkingFilter([.1, 0, 0, 0, 0, half, half], odometry_min_range=.7)
    for i in range(30):
        t = 100. + i / 10
        wall = np.array([[x - i / 10, 2., z] for x in np.arange(-10., 10., .1) for z in (0., .5)])
        cloud = _cloud(t, np.concatenate([wall, person]) @ turned.T, wide)
        rest, removed = walking.remove(cloud)
        walking.add_pose(round((t + .1) * 1e9), [(i + 1) / 10, 0, 0, 0, 0, 0, 1])
        assert len(rest) == len(cloud)  # and so the times of the first and the last point
        kept = np.isfinite(rest.field('x'))
        assert kept.sum() + len(removed) == len(cloud)
        if i > 15:
            np.testing.assert_allclose(removed, person @ turned.T, atol=1e-6)
            np.testing.assert_array_equal(rest.field('id')[kept], np.arange(len(wall)))
            assert rest.header.stamp.nanosec == cloud.header.stamp.nanosec
    assert len(walking.remove(_cloud(103., wall[:0], wide))[1]) == 0  # an empty scan


def test_ignore_walking_keeps_a_room_without_people(tmp_path: Path) -> None:
    log = tmp_path / 'log'
    _write_log(log)
    poses, removed = [], []
    for ignore in (False, True):
        session = live.Session(ODOMETRY_PARAMS, BACKEND_PARAMS, tmp_path / str(ignore),
                               ignore_walking=ignore,
                               on_scan=lambda _: removed.append(len(session.walking_points)))
        _feed(session, log)
        session.finish()
        poses.append(np.array([pose['odometry'] for pose in session.poses]))
    # This room's walls are a few scattered points a scan, new ones each time: some seem to walk.
    assert max(removed) <= 12
    np.testing.assert_allclose(*poses, atol=.01)


@pytest.mark.parametrize('frame', ['', 'a', 'imu_link', 'livox_frame'])
def test_imu_sample_from_a_serialized_message(frame: str) -> None:
    from test_python_odometry import M, TS
    header = M['std_msgs/msg/Header'](
        stamp=M['builtin_interfaces/msg/Time'](sec=1_700_000_000, nanosec=5), frame_id=frame)
    v3, q = M['geometry_msgs/msg/Vector3'], M['geometry_msgs/msg/Quaternion']
    message = M['sensor_msgs/msg/Imu'](
        header=header, orientation=q(x=.1, y=.2, z=.3, w=.4),
        orientation_covariance=np.arange(9.), angular_velocity=v3(x=1., y=2., z=3.),
        angular_velocity_covariance=np.arange(9., 18.), linear_acceleration=v3(x=4., y=5., z=6.),
        linear_acceleration_covariance=np.arange(18., 27.))
    data = bytes(TS.serialize_cdr(message, 'sensor_msgs/msg/Imu'))
    sample, expected = core.ImuSample.from_cdr(data), to_imu_sample(message)
    assert sample.header.stamp.sec == 1_700_000_000 and sample.header.stamp.nanosec == 5
    assert sample.header.frame_id == frame
    for name in ('orientation', 'orientation_covariance', 'angular_velocity',
                 'angular_velocity_covariance', 'linear_acceleration',
                 'linear_acceleration_covariance'):
        assert list(getattr(sample, name)) == list(getattr(expected, name)), name
    for broken in (b'', data[:4], data[:-1], b'\0\0' + data[2:]):  # the last says big-endian
        with pytest.raises(ValueError):
            core.ImuSample.from_cdr(broken)


def test_a_log_without_an_imu_replays_live(tmp_path: Path) -> None:
    from test_python_odometry import _write_moving_log

    _write_moving_log(tmp_path / 'log')
    odometry = {k: v for k, v in ODOMETRY_PARAMS.items() if not k.startswith('extrinsic_')}
    summary = live.replay(tmp_path / 'log', {**odometry, 'lidar_timestamps.force_relative': True},
                          BACKEND_PARAMS, tmp_path / 'out')
    assert summary['imu_messages'] == 0
    poses = np.loadtxt(tmp_path / 'out' / 'trajectory_live.tum')
    assert len(poses) == 80 and poses[:, 1].max() > 0.8 and poses[:, 1].min() < -0.8
    assert (tmp_path / 'out' / 'map.pcd').is_file()
