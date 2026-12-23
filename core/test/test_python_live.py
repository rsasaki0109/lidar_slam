"""lidarslam live without ROS 2: a session fed message by message (CI smoke test).

Uses the static box-room log of test_python_odometry. A live session must give every scan a live
pose as it is processed, the live poses must be the backend's causal trajectory, and the files
the session writes at the end must be those of the one-pass mapping (``lidarslam map``) with
the causal trajectory switched on.
"""

from __future__ import annotations

import json
from pathlib import Path

import numpy as np
import pytest

lidarslam = pytest.importorskip('lidarslam')
core = pytest.importorskip('lidarslam._core')
if not (hasattr(core, 'OdometryDriver') and hasattr(core, 'BackendPipeline')):
    pytest.skip('lidarslam built without the frontend or the backend', allow_module_level=True)
if not hasattr(core.BackendPipeline, 'set_live_pose_listener'):
    pytest.skip('lidarslam built without live poses', allow_module_level=True)

from lidarslam import live, mapping  # noqa: E402
from lidarslam.io import SensorLog  # noqa: E402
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


def _feed(session: live.Session, log: Path) -> None:
    with SensorLog(log) as sensor_log:
        for record in sensor_log.records([session.lidar_topic, session.imu_topic]):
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


DROP_PARAMS = {'drop_covered_submaps': True, 'drop_covered_window': 5,
               'distance_loop_closure': -1.0, 'drop_covered_max_references': 2}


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
    _feed(session, log)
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


def test_covered_submaps_stay_where_every_submap_is_needed(tmp_path: Path) -> None:
    with pytest.raises(ValueError, match='drop_covered'):
        live.Session(ODOMETRY_PARAMS, BACKEND_PARAMS, tmp_path / 'live', store=tmp_path / 'store',
                     drop_covered=True, detect_changes=True)
    with pytest.raises(RuntimeError, match='drop_covered_submaps'):
        live.Session(ODOMETRY_PARAMS, {**BACKEND_PARAMS, 'use_gnss': True}, tmp_path / 'live',
                     drop_covered=True)
