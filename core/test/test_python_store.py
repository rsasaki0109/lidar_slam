"""lidarslam long-term map store without ROS 2 (CI smoke test, milestone L2).

A live session on the static box-room log of test_python_odometry is added to a store. The
store's export of that one session must be, byte for byte, the map bundle the backend wrote for
it; the session must read back; rollback takes it off the map and leaves its files.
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
if not hasattr(core, 'export_store_bundle'):
    pytest.skip('lidarslam built without the map store', allow_module_level=True)

from lidarslam import live  # noqa: E402
from lidarslam.store import Store  # noqa: E402
from test_python_live import _feed  # noqa: E402
from test_python_mapping import ODOMETRY_PARAMS  # noqa: E402
from test_python_odometry import _write_log  # noqa: E402

BACKEND_PARAMS = {'registration_method': 'SMALL_GICP', 'ndt_num_threads': 1,
                  'submap_distance_threshold': 0.0}


def _bundle_files(directory: Path) -> dict[str, bytes]:
    names = ['map.pcd', 'map_projector_info.yaml', 'map_bundle.yaml', 'pose_graph.g2o']
    # A map of several sessions has no pose_graph.g2o.
    files = {name: (directory / name).read_bytes() for name in names
             if (directory / name).is_file()}
    for path in sorted((directory / 'pointcloud_map').iterdir()):
        files[f'pointcloud_map/{path.name}'] = path.read_bytes()
    return files


@pytest.mark.parametrize('points_per_pass', [None, 0])
def test_store_export_is_the_session_bundle(tmp_path: Path, points_per_pass: int | None) -> None:
    log = tmp_path / 'log'
    _write_log(log)
    params = dict(BACKEND_PARAMS)
    if points_per_pass is not None:
        params['map_save_points_per_pass'] = points_per_pass  # the assembled-map path
    summary = live.replay(log, ODOMETRY_PARAMS, params, tmp_path / 'live',
                          store=tmp_path / 'store')
    assert summary['store_session'] == '0000'

    store = Store.open(tmp_path / 'store')
    assert [entry['id'] for entry in store.sessions] == ['0000']
    entry = store.sessions[0]
    assert entry['submaps'] >= 1 and entry['live_poses'] == summary['live_poses']
    session = store.session_dir('0000')
    for name in ('submaps.bin', 'pose_graph.g2o', 'backend_params.json',
                 'odometry_params.json', 'session.json'):
        assert (session / name).is_file(), name
    assert store.backend_params('0000')['causal_trajectory_output'] is True

    # The store's export (written when the session was added) is the backend's bundle.
    backend_bundle = _bundle_files(tmp_path / 'live')
    assert _bundle_files(tmp_path / 'store' / 'export') == backend_bundle
    # And so is an export from the files alone, in a fresh process state.
    again = Store.open(tmp_path / 'store').export(tmp_path / 'again')
    assert _bundle_files(again) == backend_bundle


def test_store_rollback_and_refusals(tmp_path: Path) -> None:
    log = tmp_path / 'log'
    _write_log(log)
    live.replay(log, ODOMETRY_PARAMS, BACKEND_PARAMS, tmp_path / 'a', store=tmp_path / 'store')
    live.replay(log, ODOMETRY_PARAMS, BACKEND_PARAMS, tmp_path / 'b', store=tmp_path / 'store')
    store = Store.open(tmp_path / 'store')
    assert [entry['id'] for entry in store.sessions] == ['0000', '0001']
    # The second session never looked for the store: it is committed, but not in the map.
    assert [entry['id'] for entry in store.map_sessions] == ['0000']
    assert _bundle_files(store.export(tmp_path / 'map')) == _bundle_files(tmp_path / 'a')
    store.export(tmp_path / 'stacked', stack_sessions=True)
    manifest = (tmp_path / 'stacked' / 'map_bundle.yaml').read_text()
    assert f"submap_count: {2 * store.sessions[0]['submaps']}" in manifest
    assert not (tmp_path / 'stacked' / 'pose_graph.g2o').exists()

    removed = store.rollback()
    assert removed['id'] == '0001'
    assert [entry['id'] for entry in Store.open(tmp_path / 'store').sessions] == ['0000']
    assert (store.session_dir('0001') / 'submaps.bin').is_file()  # files stay
    index = json.loads((tmp_path / 'store' / 'store.json').read_text())
    assert index['format'] == 'lidarslam-map-store' and index['version'] == 1

    with pytest.raises(FileExistsError):
        Store.create(tmp_path / 'store')
    with pytest.raises(ValueError):
        store.commit('0000')


def test_corrupt_session_is_refused(tmp_path: Path) -> None:
    log = tmp_path / 'log'
    _write_log(log)
    live.replay(log, ODOMETRY_PARAMS, BACKEND_PARAMS, tmp_path / 'a', store=tmp_path / 'store')
    store = Store.open(tmp_path / 'store')
    submaps = store.session_dir('0000') / 'submaps.bin'
    submaps.write_bytes(submaps.read_bytes()[:-3])
    with pytest.raises(RuntimeError, match='ends early|trailing'):
        store.export(tmp_path / 'out')


@pytest.mark.parametrize('track_store', [False, True])
def test_store_startup_registration_and_island(tmp_path: Path, track_store: bool) -> None:
    log = tmp_path / 'log'
    _write_log(log)
    store_path = tmp_path / 'store'
    live.replay(log, ODOMETRY_PARAMS, BACKEND_PARAMS, tmp_path / 'base', store=store_path)
    store = Store.open(store_path)
    assert store.sessions[0]['submaps'] >= 2
    if not track_store:
        # L2 stores predate the window archive and must still support a fixed anchor.
        (store.session_dir('0000') / 'keyframe_windows.npz').unlink()

    aligned = live.replay(log, ODOMETRY_PARAMS, BACKEND_PARAMS, tmp_path / 'aligned',
                          store=store_path, initial_pose=[0.05, 0, 0, 0, 0, 0, 1],
                          track_store=track_store, height_profile=False)
    assert aligned['store_anchor_stamp_sec'] is not None
    store = Store.open(store_path)
    assert 'store_from_session' in store.sessions[1]
    assert (tmp_path / 'aligned' / 'trajectory_store.tum').stat().st_size > 0
    tracked = store.session_dir('0001') / 'store_submap_poses.npy'
    assert tracked.is_file() == track_store
    if track_store:
        assert aligned['store_tracking_observations'] >= 2
        graph = (store.session_dir('0001') / 'store_tracking_graph.g2o').read_text()
        assert 'FIX 0' in graph and 'EDGE_SE3:QUAT' in graph
    manifest = (store_path / 'export' / 'map_bundle.yaml').read_text()
    assert f"submap_count: {sum(entry['submaps'] for entry in store.sessions)}" in manifest
    # The session's trajectory along the exported map, every live pose of it.
    committed = np.loadtxt(tmp_path / 'aligned' / 'trajectory_committed.tum')
    placed = np.loadtxt(tmp_path / 'aligned' / 'trajectory_store.tum')
    assert len(committed) == len(np.loadtxt(tmp_path / 'aligned' / 'trajectory_live.tum'))
    at = np.searchsorted(committed[:, 0], placed[:, 0])
    np.testing.assert_allclose(committed[at, 0], placed[:, 0])
    assert np.abs(committed[at, 1:4] - placed[:, 1:4]).max() < 0.1
    # The map before the session: the first one's bundle.
    store.export(tmp_path / 'before', before='0001')
    manifest = (tmp_path / 'before' / 'map_bundle.yaml').read_text()
    assert f"submap_count: {store.sessions[0]['submaps']}" in manifest
    for before, match in (('0000', 'no session before'), ('0009', 'no session 0009')):
        with pytest.raises(ValueError, match=match):
            store.export(tmp_path / 'none', before=before)
    with pytest.raises(ValueError, match='output directory'):
        store.export(before='0001')

    refused = live.replay(log, ODOMETRY_PARAMS, BACKEND_PARAMS, tmp_path / 'refused',
                          store=store_path, initial_pose=[50, 0, 0, 0, 0, 0, 1],
                          track_store=track_store)
    assert refused['store_anchor_stamp_sec'] is None
    store = Store.open(store_path)
    assert 'store_from_session' not in store.sessions[2]
    assert not (store.session_dir('0002') / 'store_submap_poses.npy').exists()
    assert not (tmp_path / 'refused' / 'trajectory_store.tum').exists()
    assert not (tmp_path / 'refused' / 'trajectory_committed.tum').exists()
    assert [entry['id'] for entry in store.map_sessions] == ['0000', '0001']


def test_a_session_that_never_anchors_does_not_stop_the_map(tmp_path: Path, capsys) -> None:
    from lidarslam import map_edits, update_assessment
    from lidarslam.displacement import session_points
    log, path = tmp_path / 'log', tmp_path / 'store'
    _write_log(log)

    def drive(name, x=None):
        return live.replay(log, ODOMETRY_PARAMS, BACKEND_PARAMS, tmp_path / name, store=path,
                           initial_pose=None if x is None else [x, 0, 0, 0, 0, 0, 1],
                           height_profile=False)

    drive('base')
    before = _bundle_files(path / 'export')
    assert drive('lost', 50)['store_anchor_stamp_sec'] is None
    store = Store.open(path)
    assert [e['id'] for e in store.sessions] == ['0000', '0001']  # committed, not in the map
    assert [e['id'] for e in store.map_sessions] == ['0000']
    assert _bundle_files(path / 'export') == before

    # A later session that anchors still joins the map.
    assert drive('later', 0.05)['store_anchor_stamp_sec'] is not None
    store = Store.open(path)
    assert [e['id'] for e in store.map_sessions] == ['0000', '0002']
    manifest = (path / 'export' / 'map_bundle.yaml').read_text()
    assert f"submap_count: {sum(e['submaps'] for e in store.map_sessions)}" in manifest
    exported = _bundle_files(path / 'export')
    capsys.readouterr()
    assert _bundle_files(store.export(tmp_path / 'again')) == exported
    assert 'leaves out 0001' in capsys.readouterr().err
    messages = []
    store.export(tmp_path / 'logged', log=lambda level, text: messages.append((level, text)))
    assert any(level == 'WARN' and '0001' in text for level, text in messages)
    assert _bundle_files(store.export(tmp_path / 'first', before='0002')) == before

    # Points name their session by its place in all the committed sessions.
    points = store.points()
    assert set(np.unique(points['session'])) == {0, 2}
    pieces = []
    store.visit_points(pieces.append, max_points=1000)
    assert {piece['session'] for piece in pieces} == {0, 2}
    assert map_edits.latest_session(store) == 2
    header = map_edits.review_pack(store, tmp_path / 'pack', min_voxels=1)
    assert header['sessions'] == ['0000', '0001', '0002']
    assert all('0001' not in c['sessions'] for c in header['candidates'])
    assert all(len(p) for p in session_points(store, ['0000', '0002']).values())
    assert update_assessment.assess(store, '0002')['session'] == '0002'
    for refused in (lambda: session_points(store, ['0001']),
                    lambda: update_assessment.assess(store, '0001')):
        with pytest.raises(ValueError, match='not in the store frame'):
            refused()

    # An edit rebuilds the map too, and so does taking it back.
    voxel = points['voxel'][0].tolist()
    store.add_edit(map_edits.make_edit('human:test', 'a test',
                                       [{'op': 'remove', 'voxels': [voxel]}]))
    assert _bundle_files(path / 'export') != exported
    store.rollback_edit()
    assert _bundle_files(path / 'export') == exported


def test_live_poses_follow_the_optimized_keyframes(tmp_path: Path) -> None:
    from lidarslam.relocalization import pose_matrix
    stamps = np.arange(10) * 0.1
    poses = np.repeat(np.eye(4)[None], 10, axis=0)
    poses[:, 0, 3] = stamps * 10  # 1 m between poses along x
    # Keyframes at poses 0 and 6; the optimization moved the second one 0.5 m along y.
    keyframes = tmp_path / 'trajectory_optimized.tum'
    keyframes.write_text('0.0 0 0 0 0 0 0 1\n0.6 6 0.5 0 0 0 0 1\n')
    moved = live.optimized_poses(stamps, poses, keyframes)
    np.testing.assert_allclose(moved[:3, 1, 3], 0)  # nearest the first keyframe
    np.testing.assert_allclose(moved[4:, 1, 3], 0.5)  # nearest the second
    np.testing.assert_allclose(moved[:, 0, 3], poses[:, 0, 3])
    assert live.optimized_poses(stamps, poses, tmp_path / 'none.tum') is poses
    assert pose_matrix([0, 0, 0, 0, 0, 0, 1]).shape == (4, 4)


def test_shared_surface_graph_reopened_for_followup(tmp_path: Path) -> None:
    from lidarslam.relocalization import StartupRelocalization

    log = tmp_path / 'log'
    _write_log(log)
    store_path = tmp_path / 'store'
    prior = [0.05, 0, 0, 0, 0, 0, 1]

    live.replay(log, ODOMETRY_PARAMS, BACKEND_PARAMS, tmp_path / 'base', store=store_path)
    second = live.replay(log, ODOMETRY_PARAMS, BACKEND_PARAMS, tmp_path / 'second',
                         store=store_path, initial_pose=prior, track_shared_surfaces=True)
    assert second['store_shared_surface_observations'] == 0
    third = live.replay(log, ODOMETRY_PARAMS, BACKEND_PARAMS, tmp_path / 'third',
                        store=store_path, initial_pose=prior, track_shared_surfaces=True)
    assert third['store_shared_surface_observations'] > 0

    store = Store.open(store_path)
    assert store.sessions[2]['shared_surface_observations'] == (
        third['store_shared_surface_observations'])
    directory = store.session_dir('0002')
    graph_path = directory / 'store_tracking_graph.g2o'
    graph = graph_path.read_text()
    assert 'FIX 0' in graph
    assert 'VERTEX_SE3:QUAT 0 0 0 0 0 0 0 1' in graph
    assert sum(line.startswith('EDGE_SE3:QUAT 0 ') for line in graph.splitlines()) == (
        third['store_shared_surface_observations'])
    poses_path = directory / 'store_submap_poses.npy'
    poses = np.load(poses_path, allow_pickle=False)
    vertices = [line.split() for line in graph.splitlines() if line.startswith('VERTEX_SE3:QUAT')]
    np.testing.assert_allclose(np.asarray([v[2:5] for v in vertices[-len(poses):]], dtype=float),
                               poses[:, :3, 3], atol=1e-6)

    reopened = StartupRelocalization(store._aligned_sessions(), prior, track=True,
                                     shared_surfaces=True)
    np.testing.assert_array_equal(reopened.matcher.session_poses()[2], poses)
    fourth = live.replay(log, ODOMETRY_PARAMS, BACKEND_PARAMS, tmp_path / 'fourth',
                         store=store_path, initial_pose=prior, track_shared_surfaces=True)
    assert fourth['store_session'] == '0003'
    assert fourth['store_shared_surface_observations'] > 0
    assert (tmp_path / 'fourth' / 'trajectory_store.tum').stat().st_size > 0
    assert graph_path.read_text() == graph
    np.testing.assert_array_equal(np.load(poses_path, allow_pickle=False), poses)
    committed = Store.open(store_path).sessions
    manifest = (store_path / 'export' / 'map_bundle.yaml').read_text()
    assert f"submap_count: {sum(entry['submaps'] for entry in committed)}" in manifest


def test_change_evidence_removal_and_rollback(tmp_path: Path) -> None:
    from lidarslam.map_changes import EVIDENCE_FILE, removal_masks
    from lidarslam.relocalization import StartupRelocalization

    log = tmp_path / 'log'
    _write_log(log)
    store_path = tmp_path / 'store'
    prior = [0.05, 0, 0, 0, 0, 0, 1]
    live.replay(log, ODOMETRY_PARAMS, BACKEND_PARAMS, tmp_path / 'base',
                store=store_path, detect_changes=True)
    original = _bundle_files(store_path / 'export')
    store = Store.open(store_path)
    reference = store.session_dir('0000')
    native = StartupRelocalization(store._aligned_sessions(), prior).matcher
    evidence = core.MapChangeEvidence([str(reference)], native.session_poses())
    yz = np.arange(-.95, 1.05, .15) + .025
    rays = np.array([[7., y, z] for y in yz for z in yz], dtype='f4')
    for frame in range(10):
        evidence.observe([.75 * (frame % 2), 0., 0.], rays)
    rows = np.asarray(evidence.snapshot(), dtype=np.int64)
    assert np.any(rows[:, 8] == 2)
    assert np.all(rows[:, 6] <= 10)
    # rows() is the sorted snapshot as one array, as MapChanges.rows() used to build it.
    sorted_rows = evidence.rows()
    assert sorted_rows.dtype == np.int64 and sorted_rows.shape == rows.shape
    assert sorted_rows.tolist() == sorted(rows.tolist())

    update = live.replay(log, ODOMETRY_PARAMS, BACKEND_PARAMS, tmp_path / 'update',
                         store=store_path, initial_pose=prior, detect_changes=True)
    store = Store.open(store_path)
    path = store.session_dir(update['store_session']) / EVIDENCE_FILE
    with np.load(path, allow_pickle=False) as saved:
        assert saved['references'].tolist() == ['0000']
        assert np.any(saved['rows'][:, 5] > 0)
    # Feed the through-wall scenario to the real persistence and export path.
    np.savez_compressed(path, references=['0000'], rows=rows)
    masks = removal_masks(store, store.sessions)
    assert any(masks[0].values())
    mask_export = tmp_path / 'filtered'
    core.export_store_bundle([str(reference)], store.backend_params('0000'), str(mask_export),
                             removed=masks[:1])
    assert (mask_export / 'map.pcd').stat().st_size < len(original['map.pcd'])
    store.export()

    assert store.rollback()['id'] == '0001'
    assert path.is_file()
    assert _bundle_files(store_path / 'export') == original


def test_change_evidence_is_read_in_blocks(tmp_path: Path) -> None:
    from lidarslam.map_changes import _blocks
    rows = np.arange(70, dtype=np.int64).reshape(10, 7)
    np.savez_compressed(tmp_path / 'a.npz', rows=rows, turned=np.asfortranarray(rows),
                        none=rows[:0])
    with np.load(tmp_path / 'a.npz') as archive:
        blocks = list(_blocks(archive, 'rows', 4))
        assert [len(block) for block in blocks] == [4, 4, 2]
        np.testing.assert_array_equal(np.concatenate(blocks), rows)
        np.testing.assert_array_equal(np.concatenate(list(_blocks(archive, 'turned', 4))), rows)
        assert [block.shape for block in _blocks(archive, 'none')] == [(0, 7)]


def test_new_point_filter_keeps_repeated_hits_and_rolls_back(tmp_path: Path) -> None:
    from lidarslam.map_changes import EVIDENCE_FILE, removal_masks

    log = tmp_path / 'log'
    _write_log(log)
    store_path = tmp_path / 'store'
    live.replay(log, ODOMETRY_PARAMS, BACKEND_PARAMS, tmp_path / 'base', store=store_path)
    original = _bundle_files(store_path / 'export')
    update = live.replay(log, ODOMETRY_PARAMS, BACKEND_PARAMS, tmp_path / 'update',
                         store=store_path, initial_pose=[0.05, 0, 0, 0, 0, 0, 1],
                         filter_new_points=True)
    store = Store.open(store_path)
    directory = store.session_dir('0001')
    archive = directory / EVIDENCE_FILE
    with np.load(archive, allow_pickle=False) as data:
        persisted = data['new_rows']
    assert update['store_suppressed_new_voxels'] == len(persisted) > 0
    assert any(removal_masks(store, store.sessions)[1].values())

    line = np.arange(-1, 1, .10) + .025
    repeated = np.array([[4., y, z] for y in line for z in line], dtype='f4')
    transient = np.array([[-4., y, z] for y in line for z in line], dtype='f4')
    evidence = core.NewPointEvidence()
    evidence.observe([0., 0., 0.], np.concatenate((repeated, transient)))
    empty = np.empty((0, 3), dtype='f4')
    evidence.observe([0., 0., 0.], empty)
    evidence.observe([0., 0., 0.], empty)
    all_unconfirmed = {tuple(row) for row in evidence.suppression_mask(
        str(directory), {0: np.eye(4)}, [0., 0., 0.])}
    for _ in range(2):
        evidence.observe([0., 0., 0.], repeated)
    remaining = {tuple(row) for row in evidence.suppression_mask(
        str(directory), {0: np.eye(4)}, [0., 0., 0.])}
    assert remaining < all_unconfirmed
    assert all(row[1] > 0 for row in all_unconfirmed - remaining)
    assert any(row[1] < 0 for row in remaining)
    through_wall = repeated * 1.75
    for _ in range(4):
        evidence.observe([0., 0., 0.], through_wall)
    cleared = {tuple(row) for row in evidence.suppression_mask(
        str(directory), {0: np.eye(4)}, [0., 0., 0.])}
    assert remaining < cleared
    assert store.rollback()['id'] == '0001'
    assert archive.is_file()
    assert _bundle_files(store_path / 'export') == original


def test_live_store_launch_area_localizes_without_initial_pose(tmp_path: Path) -> None:
    log = tmp_path / 'log'
    _write_log(log)
    path = tmp_path / 'store'
    live.replay(log, ODOMETRY_PARAMS, BACKEND_PARAMS, tmp_path / 'base', store=path)
    out = tmp_path / 'update'
    summary = live.replay(log, ODOMETRY_PARAMS, BACKEND_PARAMS, out, store=path,
                          start_near_first_submap=True, track_store=True)
    assert 0 <= summary['store_anchor_stamp_sec'] - summary['store_start_stamp_sec'] <= 10
    assert summary['store_tracking_observations'] > 0
    assert summary['mean_processing_seconds_per_scan'] > 0
    assert (out / 'trajectory_store.tum').is_file()


def test_an_initial_pose_given_to_a_running_session_anchors_it(tmp_path: Path) -> None:
    log = tmp_path / 'log'
    _write_log(log)
    path = tmp_path / 'store'
    live.replay(log, ODOMETRY_PARAMS, BACKEND_PARAMS, tmp_path / 'base', store=path)
    scans = []
    session = live.Session(ODOMETRY_PARAMS, BACKEND_PARAMS, tmp_path / 'update', store=path,
                           wait_for_initial_pose=True, commit='anchored', spill_clouds=True,
                           on_scan=scans.append)
    with pytest.raises(RuntimeError, match='no odometry'):
        session.set_initial_pose(0., 0., 0.)
    _feed(session, log)
    assert len(scans) == session.pose_count and len(scans[0]['deskewed_scan']) > 0
    assert not session.anchored and 'store_pose' not in session.poses[-1]
    with pytest.raises(ValueError, match='finite'):
        session.set_initial_pose(float('nan'), 0., 0.)
    # Nothing arrives after the pose, as from a robot standing still: the latest submap decides.
    x, y = session.poses[-1]['map'][:2]
    assert not session.set_initial_pose(x + 50., y, 0.)
    assert session.set_initial_pose(x + .3, y - .2, .05)
    assert session.anchored
    with pytest.raises(RuntimeError, match='already anchored'):
        session.set_initial_pose(x, y, 0.)
    summary = session.finish()
    transform = np.asarray(summary['store_from_session'])
    np.testing.assert_allclose(transform[:3, 3], 0., atol=.1)
    assert summary['store_session'] == '0001'
    assert not (tmp_path / 'update' / 'submap_clouds.spill').exists()
    # What the store keeps for replays does not name this run's temporary file.
    assert 'submap_cloud_spill_path' not in Store.open(path).backend_params('0001')


def test_the_store_knows_when_another_place_fits_better(tmp_path: Path) -> None:
    from lidarslam.relocalization import StartupRelocalization, unpack_window
    log = tmp_path / 'log'
    _write_log(log)
    path = tmp_path / 'store'
    live.replay(log, ODOMETRY_PARAMS, BACKEND_PARAMS, tmp_path / 'base', store=path)
    aligned = Store.open(path)._aligned_sessions()
    matcher = StartupRelocalization(aligned, None, waiting=True).matcher
    true = np.asarray(matcher.session_poses()[0][0])
    with np.load(Path(aligned[0][0]) / 'keyframe_windows.npz') as windows:
        points = np.asarray(unpack_window(windows['0']), dtype=np.float32)
    assert matcher.better_elsewhere(points, true) is None
    wrong = true.copy()
    wrong[:3, 3] += [3., 0., 0.]
    np.testing.assert_allclose(matcher.better_elsewhere(points, wrong)[:3, 3], true[:3, 3],
                               atol=.3)
    assert matcher.better_elsewhere(np.zeros((0, 3), np.float32), true) is None


def test_the_closest_place_beyond_the_gate_is_tried(tmp_path: Path) -> None:
    from lidarslam.relocalization import (ANYWHERE_BEYOND_GATE, ANYWHERE_DESCRIPTOR_GATE,
                                          StartupRelocalization, unpack_window)
    log = tmp_path / 'log'
    _write_log(log)
    path = tmp_path / 'store'
    live.replay(log, ODOMETRY_PARAMS, BACKEND_PARAMS, tmp_path / 'base', store=path)
    aligned = Store.open(path)._aligned_sessions()
    matcher = StartupRelocalization(aligned, None, waiting=True).matcher
    true = np.asarray(matcher.session_poses()[0][0])
    with np.load(Path(aligned[0][0]) / 'keyframe_windows.npz') as windows:
        points = np.asarray(unpack_window(windows['0']), dtype=np.float32)

    def seen(count):
        """The place with ``count`` stray points above it, which move its Scan Context away."""
        random = np.random.default_rng(3)
        angle, distance = random.uniform(0, 2 * np.pi, count), random.uniform(1, 30, count)
        stray = np.stack([distance * np.cos(angle), distance * np.sin(angle),
                          np.full(count, points[:, 2].max() + 3)], axis=1)
        return np.concatenate([points, stray.astype(np.float32)])

    near, far = seen(60), seen(90)
    assert ANYWHERE_DESCRIPTOR_GATE < matcher.rank_anywhere(near, 1)[0][0] < .26
    assert matcher.match_anywhere(near) is None
    _, pose = matcher.match_anywhere(near, ANYWHERE_BEYOND_GATE)
    np.testing.assert_allclose(pose, true, atol=.05)
    # Farther than 0.26 places that only look alike were found, so nothing is tried.
    assert matcher.rank_anywhere(far, 1)[0][0] > .26
    assert matcher.match_anywhere(far, ANYWHERE_BEYOND_GATE) is None


def test_the_height_reference_from_pieces_is_the_one_from_all_points(tmp_path: Path) -> None:
    from lidarslam import _core
    from lidarslam import height_check
    from lidarslam.relocalization import tracked_poses
    log = tmp_path / 'log'
    _write_log(log)
    path = tmp_path / 'store'
    live.replay(log, ODOMETRY_PARAMS, BACKEND_PARAMS, tmp_path / 'base', store=path)
    live.replay(log, ODOMETRY_PARAMS, BACKEND_PARAMS, tmp_path / 'update', store=path,
                initial_pose=[.05, 0, 0, 0, 0, 0, 1])
    store = Store.open(path)
    points = store.points()
    pieces: list[dict] = []
    store.visit_points(pieces.append, max_points=1000)
    assert len(pieces) > 2
    for key in ('xyz', 'submap', 'state'):
        np.testing.assert_array_equal(np.concatenate([p[key] for p in pieces]), points[key])
    np.testing.assert_array_equal(
        np.concatenate([np.full(len(p['state']), p['session']) for p in pieces]),
        points['session'])

    (first, a), (second, b) = store._aligned_sessions()
    first_points = points['xyz'][points['session'] == 0]
    mine = points['session'] == 1
    poses = height_check.submap_poses([second], [b])[0]
    whole = height_check.ground_differences(first_points, points['xyz'][mine],
                                            points['submap'][mine], poses)
    read = _core.store_point_chunks
    try:
        _core.store_point_chunks = lambda dirs, visit, **kw: read(dirs, visit, 700, **kw)
        found = height_check.ground_reference([(first, a)], second, b)
    finally:
        _core.store_point_chunks = read
    assert len(whole) > 0
    for key in ('index', 'local', 'height'):
        np.testing.assert_array_equal(getattr(found, key), getattr(whole, key))
    # The stored ground is read once for several steps, and again beyond the box that was read.
    stored, reads = height_check.StoredGround([(first, a)]), []

    def counted(dirs, visit, **kw):
        reads.extend(d for d in dirs if d == str(first))
        read(dirs, visit, **kw)

    try:
        _core.store_point_chunks = counted
        shared = [height_check.ground_reference([(first, a)], second, b, stored)
                  for _ in range(2)]
        assert len(reads) == 1
        lo, hi = first_points[:, :2].min(axis=0), first_points[:, :2].max(axis=0)
        assert stored.around(lo, hi) is not None and len(reads) == 1
        assert stored.around(lo + 100., hi + 100.) is None and len(reads) == 2
    finally:
        _core.store_point_chunks = read
    for found in shared:
        for key in ('index', 'local', 'height'):
            np.testing.assert_array_equal(getattr(found, key), getattr(whole, key))
    with pytest.raises(ValueError, match='transform'):
        read([first, second], pieces.append, transforms=[np.eye(4)])

    matcher = _core.StoreRelocalizer([first, second], [np.asarray(a), np.asarray(b)], [{}, {}],
                                     [tracked_poses(first), tracked_poses(second)])
    for mine, theirs in zip(height_check.submap_poses([first, second], [a, b]),
                            matcher.session_poses()):
        np.testing.assert_array_equal(mine, np.array(theirs))


def test_a_session_with_its_clouds_on_disk_is_stored_the_same(tmp_path: Path) -> None:
    log = tmp_path / 'log'
    _write_log(log)
    written = []
    for name, spill in (('memory', False), ('disk', True)):
        path = tmp_path / f'store_{name}'
        session = live.Session(ODOMETRY_PARAMS, {**BACKEND_PARAMS, 'refine': False},
                               tmp_path / name, store=path, spill_clouds=spill)
        _feed(session, log)
        session.finish()
        store = Store.open(path)
        written.append((store.session_dir('0000') / 'submaps.bin').read_bytes())
    assert len(written[0]) > 1000
    assert written[0] == written[1]
    # A cut file is refused when it is opened, not when its last scan is read.
    (store.session_dir('0000') / 'submaps.bin').write_bytes(written[0][:-1])
    with pytest.raises(RuntimeError, match='ends early'):
        store.export(tmp_path / 'cut')


@pytest.mark.parametrize('commit', ['anchored', 'never'])
def test_a_session_kept_out_leaves_the_store_as_it_was(tmp_path: Path, commit: str) -> None:
    log = tmp_path / 'log'
    _write_log(log)
    path = tmp_path / 'store'
    live.replay(log, ODOMETRY_PARAMS, BACKEND_PARAMS, tmp_path / 'base', store=path)
    session = live.Session(ODOMETRY_PARAMS, BACKEND_PARAMS, tmp_path / 'update', store=path,
                           wait_for_initial_pose=True, commit=commit,
                           keep_poses=commit != 'never')
    _feed(session, log)
    summary = session.finish()
    assert 'store_refused' in summary and 'store_session' not in summary
    store = Store.open(path)
    assert [entry['id'] for entry in store.sessions] == ['0000']
    store.export()


def test_refined_visibility_counts_free_space_before_first_hit(tmp_path: Path) -> None:
    from lidarslam.map_changes import EVIDENCE_FILE

    log = tmp_path / 'log'
    _write_log(log)
    path = tmp_path / 'store'
    live.replay(log, ODOMETRY_PARAMS, BACKEND_PARAMS, tmp_path / 'base', store=path)
    original = _bundle_files(path / 'export')
    summary = live.replay(log, ODOMETRY_PARAMS, BACKEND_PARAMS, tmp_path / 'update',
                          store=path, initial_pose=[.05, 0, 0, 0, 0, 0, 1],
                          refine_visibility=True)
    store = Store.open(path)
    directory = store.session_dir('0001')
    assert store.sessions[1]['map_change_refined_visibility']
    with np.load(directory / EVIDENCE_FILE, allow_pickle=False) as data:
        assert summary['store_suppressed_new_voxels'] == len(data['new_rows'])

    values = np.arange(-1, 1, .075) + .025
    wall = np.array([[4., y, z] for y in values for z in values], dtype='f4')
    clear = wall * 1.75
    origin = [0., 0., 0.]
    together = core.RefinedNewPointEvidence()
    hits_only = core.RefinedNewPointEvidence()
    for _ in range(4):
        together.observe(origin, clear)
    for _ in range(3):
        together.observe(origin, wall)
        hits_only.observe(origin, wall)
    arguments = (str(directory), {0: np.eye(4)}, origin)
    masked = {tuple(row) for row in together.suppression_mask(*arguments)}
    supported = {tuple(row) for row in hits_only.suppression_mask(*arguments)}
    assert supported < masked

    assert store.rollback()['id'] == '0001'
    assert _bundle_files(path / 'export') == original


def test_height_differences_compare_overlapping_paths() -> None:
    from lidarslam.height_check import height_differences
    reference = np.array([[x, 0., 0.] for x in np.arange(0., 10., .5)])
    # The update follows the same line, 2 m higher after x = 5, and leaves it at x = 20.
    update = np.array([[x, .1, 2. if x >= 5. else 0.] for x in np.arange(0., 25., 1.)])
    differences = height_differences(reference, update)
    assert len(differences) == 10  # x = 0..9; the reference ends at 9.5
    assert np.allclose(differences, [0.] * 5 + [2.] * 5)


def test_height_differences_keep_stacked_levels_apart() -> None:
    from lidarslam.height_check import height_differences
    line = np.arange(0., 10., .5)
    # The stored paths pass under (z = 0) and over (z = 3.9) the same place, five times as often
    # under; two stray positions at z = 8 are too few to be a level.
    reference = np.array([[x, 0., 0.] for x in line for _ in range(5)] +
                         [[x, 0., 3.9] for x in line] + [[4., 0., 8.], [4.2, 0., 8.]])
    upper = np.array([[x, .1, 3.95] for x in range(10)])
    assert np.allclose(height_differences(reference, upper), .05)
    # A session drifting between the levels is still off by its distance to the nearest one.
    between = np.array([[x, .1, 1.5] for x in range(10)])
    assert np.allclose(height_differences(reference, between), 1.5)


def test_height_differences_are_those_of_a_plain_loop() -> None:
    from lidarslam.height_check import HeightReference, LEVEL_GAP_M
    rng = np.random.default_rng(3)
    for count, spread in ((400, 12.), (60, 30.), (1, 1.), (0, 1.)):
        # Three levels, one too close to the next to be its own.
        reference = np.c_[rng.uniform(-spread, spread, (count, 2)),
                          rng.choice([0., 1.5, 6.], count) + rng.normal(0, .1, count)]
        update = np.c_[rng.uniform(-spread - 3, spread + 3, (200, 2)), rng.uniform(-2, 8, 200)]
        expected = []
        for i, position in enumerate(update):
            near = np.sum((reference[:, :2] - position[:2]) ** 2, axis=1) <= 1.5 ** 2
            heights = np.sort(reference[near, 2])
            levels = np.split(heights, np.flatnonzero(np.diff(heights) > LEVEL_GAP_M) + 1)
            medians = np.array([np.median(level) for level in levels if len(level) >= 3])
            if len(medians):
                nearest = medians[np.argmin(np.abs(medians - position[2]))]
                expected.append((position[2] - nearest, i))
        differences, index = HeightReference(reference).differences(update, with_index=True)
        assert list(zip(differences.tolist(), index.tolist())) == expected
        assert (len(expected) > 20) == (count == 400)


def test_fit_tilt_recovers_a_tilted_session() -> None:
    from lidarslam.height_check import fit_tilt, tilt_matrix
    xs, ys = np.meshgrid(np.arange(0.0, 34.0, 1.0), np.arange(0.0, 34.0, 1.0))
    reference = np.c_[xs.ravel(), ys.ravel(), np.zeros(xs.size)]
    xs, ys = np.meshgrid(np.arange(0.5, 33.0, 3.0), np.arange(0.5, 33.0, 3.0))
    flat = np.c_[xs.ravel(), ys.ravel(), np.zeros(xs.size)]
    tilt = tilt_matrix(np.radians(0.5), np.radians(-1.0), -0.4, flat[0])
    update = flat @ tilt[:3, :3].T + tilt[:3, 3]
    fit = fit_tilt(reference, update)
    assert fit['p95_abs_dz_before_m'] > 0.5
    assert abs(fit['roll_deg'] + 0.5) <= 0.25 and abs(fit['pitch_deg'] - 1.0) <= 0.25
    assert fit['p95_abs_dz_after_m'] < 0.1
    corrected = update @ fit['correction'][:3, :3].T + fit['correction'][:3, 3]
    assert np.abs(corrected[:, 2]).max() < 0.15
    # Too little overlap: no fit.
    assert fit_tilt(reference, update[:10]) is None


def test_a_short_overlap_gets_a_height_offset_only() -> None:
    from lidarslam.height_check import (fit_correction, MIN_OFFSET, SHORT_OVERLAP, tilt_matrix)
    xs, ys = np.meshgrid(np.arange(0.0, 34.0, 1.0), np.arange(0.0, 34.0, 1.0))
    reference = np.c_[xs.ravel(), ys.ravel(), np.zeros(xs.size)]
    xs, ys = np.meshgrid(np.arange(0.5, 33.0, 3.0), np.arange(0.5, 33.0, 3.0))
    flat = np.c_[xs.ravel(), ys.ravel(), np.zeros(xs.size)]
    tilt = tilt_matrix(np.radians(0.5), np.radians(-1.0), -0.4, flat[0])
    update = flat @ tilt[:3, :3].T + tilt[:3, 3]
    assert len(update) >= SHORT_OVERLAP
    # A long overlap: the tilt is fitted.
    long = fit_correction(reference, update)
    assert 'offset_only' not in long and abs(long['pitch_deg'] - 1.0) <= 0.25
    # A short one: no tilt, the session is shifted by minus its median height difference.
    short = update[:SHORT_OVERLAP - 1]
    fit = fit_correction(reference, short)
    assert fit['offset_only'] and fit['roll_deg'] == 0.0 and fit['pitch_deg'] == 0.0
    assert np.isclose(fit['offset_m'], np.median(short[:, 2]), atol=1e-3)
    shifted = short @ fit['correction'][:3, :3].T + fit['correction'][:3, 3]
    assert np.allclose(shifted[:, :2], short[:, :2])
    assert np.isclose(np.median(shifted[:, 2]), 0.0, atol=1e-3)
    # Too short for an offset: nothing.
    assert fit_correction(reference, update[:MIN_OFFSET - 1]) is None


def test_no_height_profile_on_a_short_overlap(tmp_path: Path, monkeypatch) -> None:
    from lidarslam import height_check
    reference = np.array([[x, y, 0.] for x in np.arange(0., 200., .5) for y in (-.5, 0., .5)])
    xs = np.arange(0., height_check.SHORT_OVERLAP - 1.)
    poses = np.tile(np.eye(4), (len(xs), 1, 1))
    poses[:, 0, 3] = xs
    poses[:, 2, 3] = xs * .01
    stored = np.tile(np.eye(4), (len(reference), 1, 1))
    stored[:, :3, 3] = reference
    monkeypatch.setattr(height_check, 'submap_poses',
                        lambda directories, transforms: [stored, poses])
    result = height_check.profile([('stored', np.eye(4))], tmp_path, np.eye(4))
    assert result == {'corrected': False, 'short_overlap': True}
    assert not (tmp_path / 'store_submap_poses.npy').exists()


def test_fit_profile_removes_drift_that_grows_inside_a_session() -> None:
    from lidarslam.height_check import fit_profile
    reference = np.array([[x, y, 0.] for x in np.arange(0., 200., .5) for y in (-.5, 0., .5)])
    # A drive along the reference that climbs 3 m over its last 50 submaps.
    xs = np.arange(0., 200., 1.)
    update = np.c_[xs, np.zeros_like(xs), np.clip((xs - 150.) * .06, 0., None)]
    fit = fit_profile(reference, update)
    assert fit['p95_abs_dz_before_m'] > 2.
    assert fit['p95_abs_dz_after_m'] < .3
    assert abs(fit['offsets'][-1] - update[-1, 2]) < .5 and abs(fit['offsets'][0]) < .05
    # Beyond the overlap the outer knot's offset holds; too little overlap: no fit.
    longer = fit_profile(reference, np.r_[update, [[x, 50., 0.] for x in range(10)]])['offsets']
    assert np.allclose(longer[-10:], longer[len(update) - 1])
    assert fit_profile(reference, update[:10]) is None


def test_stretches_moved_on_little_shared_ground_are_reported() -> None:
    from lidarslam import height_check
    # A flat drive on the stored path for 100 submaps, then beside it; the last ground compared,
    # at the edge of the map, reads 1.2 m low and the profile holds that to the end.
    offsets = np.interp(np.arange(200.), [90., 120.], [0., -1.2])
    on_path = np.arange(100)
    stretch, = height_check.unverified_stretches(offsets, on_path)
    assert (stretch['first_submap'], stretch['last_submap']) == (100, 199)
    assert stretch['raised_m'] == pytest.approx(1.2 - .36, abs=1e-3)
    # Nothing to report: a small move, a change that verified submaps show, a line between two.
    assert height_check.unverified_stretches(offsets * .1, on_path) == []
    assert height_check.unverified_stretches(offsets, np.arange(125)) == []
    assert height_check.unverified_stretches(np.linspace(0., 2., 200), [0, 199]) == []
    assert height_check.unverified_stretches(offsets, []) == []


def test_ground_reference_knows_the_share_of_ground_compared() -> None:
    from lidarslam.height_check import ground_differences
    x, y = np.meshgrid(np.arange(0., 20., .2), np.arange(0., 10., .2))
    ground = np.c_[x.ravel(), y.ravel(), np.zeros(x.size)]
    stored = ground[ground[:, 0] < 5.]
    seen = ground_differences(stored, ground, np.zeros(len(ground), int), np.eye(4)[None])
    assert len(seen) == 1 and seen.share[0] == pytest.approx(.26, abs=.02)


def test_height_profile_writes_lowered_submap_poses(tmp_path: Path, monkeypatch) -> None:
    from lidarslam import height_check
    log = tmp_path / 'log'
    _write_log(log)
    store_path = tmp_path / 'store'
    live.replay(log, ODOMETRY_PARAMS, BACKEND_PARAMS, tmp_path / 'base', store=store_path)
    fits = []

    def lowering(reference, update, ground=None):
        fits.append(len(update))
        return {'knots': 1, 'compared_submaps': len(update), 'max_abs_offset_m': .2,
                'p95_abs_dz_before_m': .2, 'p95_abs_dz_after_m': 0.,
                'offsets': np.full(len(update), .2)}

    monkeypatch.setattr(height_check, 'fit_profile', lowering)
    monkeypatch.setattr(height_check, 'MIN_COMPARED', 10 ** 6)  # no tilt fit
    monkeypatch.setattr(height_check, 'SHORT_OVERLAP', 0)  # the short test drive: still fit
    stretch = {'first_submap': 1, 'last_submap': 2, 'raised_m': -.4}
    monkeypatch.setattr(height_check, 'unverified_stretches', lambda offsets, verified: [stretch])
    messages = []
    summary = live.replay(log, ODOMETRY_PARAMS, BACKEND_PARAMS, tmp_path / 'update',
                          store=store_path, initial_pose=[0.05, 0, 0, 0, 0, 0, 1],
                          height_profile=True, log=lambda *message: messages.append(message))
    entry = Store.open(store_path).sessions[1]
    assert entry['store_height_profile']['unverified_stretches'] == [stretch]
    assert any(level == 'WARN' and '0001: submaps 1-2 were lowered by up to 0.4 m' in text
               for level, text in messages)
    assert entry['store_height_profile']['max_abs_offset_m'] == .2
    assert summary['store_height_profile']['corrected']
    directory = store_path / 'sessions' / '0001'
    lowered = np.load(directory / 'store_submap_poses.npy')
    assert fits == [len(lowered)]
    # The committed poses are the rigid ones 0.2 m lower.
    (directory / 'store_submap_poses.npy').unlink()
    rigid = height_check.submap_poses([directory], [entry['store_from_session']])[0]
    assert np.allclose(lowered[:, 2, 3], rigid[:, 2, 3] - .2)
    assert np.allclose(lowered[:, :2, 3], rigid[:, :2, 3])

    # Turned off, no submap poses are written.
    summary = live.replay(log, ODOMETRY_PARAMS, BACKEND_PARAMS, tmp_path / 'update2',
                          store=store_path, initial_pose=[0.05, 0, 0, 0, 0, 0, 1],
                          height_profile=False)
    assert 'store_height_profile' not in summary
    assert not (store_path / 'sessions' / '0002' / 'store_submap_poses.npy').exists()


def test_change_evidence_is_traced_where_the_session_is_committed(tmp_path: Path,
                                                                  monkeypatch) -> None:
    import shutil

    from lidarslam import height_check
    from lidarslam.map_changes import EVIDENCE_FILE, MapChanges
    log = tmp_path / 'log'
    _write_log(log)
    base = tmp_path / 'base_store'
    live.replay(log, ODOMETRY_PARAMS, BACKEND_PARAMS, tmp_path / 'base', store=base,
                detect_changes=True)
    traced = []
    trace = MapChanges._trace

    def recording(self, world_from_base, submap, sample, endpoints):
        traced[-1].append(np.array(world_from_base))
        trace(self, world_from_base, submap, sample, endpoints)

    monkeypatch.setattr(MapChanges, '_trace', recording)

    def update(name, **options):
        store_path = tmp_path / name
        shutil.copytree(base, store_path)
        traced.append([])
        live.replay(log, ODOMETRY_PARAMS, BACKEND_PARAMS, tmp_path / f'{name}_run',
                    store=store_path, initial_pose=[0.05, 0, 0, 0, 0, 0, 1],
                    detect_changes=True, **options)
        with np.load(store_path / 'sessions' / '0001' / EVIDENCE_FILE) as evidence:
            return evidence['rows']

    immediate = update('immediate', correct_tilt=False, height_profile=False)
    assert traced[-1]
    # Deferred, without a correction to apply, the evidence is that of the immediate trace.
    monkeypatch.setattr(height_check, 'MIN_COMPARED', 10 ** 6)
    monkeypatch.setattr(height_check, 'SHORT_OVERLAP', 0)
    deferred = update('deferred')
    assert np.array_equal(deferred, immediate)
    assert all(np.array_equal(a, b) for a, b in zip(traced[-1], traced[0]))

    # With a correction, every scan is traced where the corrected session places it.
    lowered = np.eye(4)
    lowered[2, 3] = -0.6
    monkeypatch.setattr(height_check, 'correct', lambda aligned, directory, transform, stored: {
        'corrected': True, 'roll_deg': 0.0, 'pitch_deg': 0.0, 'offset_m': 0.6,
        'store_from_session': (lowered @ np.asarray(transform)).tolist()})
    corrected = update('corrected', height_profile=False)
    assert len(traced[-1]) == len(traced[0])
    assert all(np.allclose(a, lowered @ b) for a, b in zip(traced[-1], traced[0]))
    assert not np.array_equal(corrected, immediate)


def test_tilt_correction_replaces_the_committed_transform(tmp_path: Path, monkeypatch) -> None:
    from lidarslam import height_check
    log = tmp_path / 'log'
    _write_log(log)
    store_path = tmp_path / 'store'
    live.replay(log, ODOMETRY_PARAMS, BACKEND_PARAMS, tmp_path / 'base', store=store_path)

    lowered = np.eye(4)
    lowered[2, 3] = -0.3
    checked = []

    def corrected(aligned, directory, transform, stored=None):
        return {'corrected': True, 'roll_deg': 0.0, 'pitch_deg': 0.0, 'offset_m': 0.3,
                'store_from_session': (lowered @ np.asarray(transform)).tolist()}

    def passing(aligned, directory, transform, limit, stored=None):
        checked.append(np.asarray(transform))
        return {'compared_submaps': 30, 'limit_m': limit, 'refused': False}

    monkeypatch.setattr(height_check, 'correct', corrected)
    monkeypatch.setattr(height_check, 'check', passing)
    summary = live.replay(log, ODOMETRY_PARAMS, BACKEND_PARAMS, tmp_path / 'update',
                          store=store_path, initial_pose=[0.05, 0, 0, 0, 0, 0, 1],
                          height_profile=False)
    entry = Store.open(store_path).sessions[1]
    anchor = np.asarray(entry['store_from_session_uncorrected'])
    assert np.allclose(entry['store_from_session'], lowered @ anchor)
    assert np.allclose(summary['store_from_session'], entry['store_from_session'])
    assert summary['store_tilt_correction']['offset_m'] == 0.3
    assert len(checked) == 1 and np.allclose(checked[0], entry['store_from_session'])
    session = json.loads((store_path / 'sessions' / '0001' / 'session.json').read_text())
    assert np.allclose(session['store_from_session'], entry['store_from_session'])

    # Turned off, the anchor transform is committed.
    live.replay(log, ODOMETRY_PARAMS, BACKEND_PARAMS, tmp_path / 'update2', store=store_path,
                initial_pose=[0.05, 0, 0, 0, 0, 0, 1], correct_tilt=False, height_profile=False)
    entry = Store.open(store_path).sessions[2]
    assert 'store_from_session_uncorrected' not in entry
    assert np.allclose(np.asarray(entry['store_from_session'])[:3, 3], anchor[:3, 3])


def test_height_check_keeps_a_drifting_session_out(tmp_path: Path, monkeypatch) -> None:
    from lidarslam import height_check
    log = tmp_path / 'log'
    _write_log(log)
    store_path = tmp_path / 'store'
    live.replay(log, ODOMETRY_PARAMS, BACKEND_PARAMS, tmp_path / 'base', store=store_path)
    export = _bundle_files(store_path / 'export')

    checked = []

    def drifting(aligned, directory, transform, limit, stored=None):
        checked.append((len(aligned), Path(directory).name, limit))
        return {'compared_submaps': 30, 'limit_m': limit, 'refused': True,
                'median_dz_m': 1.0, 'p95_abs_dz_m': 3.0}

    monkeypatch.setattr(height_check, 'check', drifting)
    summary = live.replay(log, ODOMETRY_PARAMS, BACKEND_PARAMS, tmp_path / 'update',
                          store=store_path, initial_pose=[0.05, 0, 0, 0, 0, 0, 1],
                          detect_changes=True)
    assert checked == [(1, '0001', live.MAX_HEIGHT_DRIFT_M)]
    assert '3.0 m height difference' in summary['store_refused']
    assert 'store_session' not in summary
    store = Store.open(store_path)
    assert len(store.sessions) == 1
    assert (store.session_dir('0001') / 'submaps.bin').is_file()  # written, not committed
    assert (tmp_path / 'update' / 'odometry_tum.txt').stat().st_size > 0
    assert _bundle_files(store_path / 'export') == export

    # Turned off, the same update joins the store.
    summary = live.replay(log, ODOMETRY_PARAMS, BACKEND_PARAMS, tmp_path / 'update2',
                          store=store_path, initial_pose=[0.05, 0, 0, 0, 0, 0, 1],
                          detect_changes=True, max_height_drift=0)
    assert len(checked) == 1 and 'store_refused' not in summary
    assert len(Store.open(store_path).sessions) == 2


def _written_session(store: Store) -> str:
    """A session directory that commit accepts (its contents are not read here)."""
    session_id, directory = store.new_session()
    (directory / 'submaps.bin').write_bytes(b'')
    return session_id


def test_robots_sharing_a_store_never_drop_each_others_commits(tmp_path: Path) -> None:
    Store.create(tmp_path / 'store')
    robot_a, robot_b = Store.open(tmp_path / 'store'), Store.open(tmp_path / 'store')
    # Both opened the empty store; their new sessions still get distinct directories.
    first, second = _written_session(robot_a), _written_session(robot_b)
    assert first != second
    robot_a.commit(first)
    entry = robot_b.commit(second)  # robot_b's list predates robot_a's commit
    assert entry['concurrent_with'] == [first]
    assert [e['id'] for e in Store.open(tmp_path / 'store').sessions] == [first, second]
    assert 'concurrent_with' not in Store.open(tmp_path / 'store').sessions[0]
    # A rollback through a stale handle takes the latest session off, not its own view's.
    assert robot_a.rollback()['id'] == second
    assert [e['id'] for e in Store.open(tmp_path / 'store').sessions] == [first]


def _commit_one(path: str) -> None:
    store = Store.open(path)
    store.commit(_written_session(store))


def test_concurrent_processes_all_commit(tmp_path: Path) -> None:
    import multiprocessing
    Store.create(tmp_path / 'store')
    context = multiprocessing.get_context('fork')
    workers = [context.Process(target=_commit_one, args=(str(tmp_path / 'store'),))
               for _ in range(8)]
    for worker in workers:
        worker.start()
    for worker in workers:
        worker.join()
        assert worker.exitcode == 0
    assert len({e['id'] for e in Store.open(tmp_path / 'store').sessions}) == 8


def test_an_export_built_from_an_old_list_is_dropped(tmp_path: Path, monkeypatch) -> None:
    from lidarslam import store as store_module
    Store.create(tmp_path / 'store')
    writer = Store.open(tmp_path / 'store')
    writer.commit(_written_session(writer))
    exporter = Store.open(tmp_path / 'store')

    def build(dirs, params, out, log=None, **extra):
        Path(out).mkdir()
        (Path(out) / 'sessions.txt').write_text(str(len(dirs)))
        if len(dirs) == 1:  # another robot commits while this bundle is built
            writer.commit(_written_session(writer), {'store_from_session': np.eye(4).tolist()})

    monkeypatch.setattr(store_module._core, 'export_store_bundle', build)
    monkeypatch.setattr(Store, 'backend_params', lambda self, session_id: {})
    final = exporter.export()
    assert not final.exists()  # the one-session bundle was not installed
    assert not list((tmp_path / 'store').glob('export.tmp.*'))
    Store.open(tmp_path / 'store').export()
    assert (final / 'sessions.txt').read_text() == '2'


def test_the_native_ground_lookup_agrees_with_a_search_tree() -> None:
    from lidarslam import _core, height_check as check
    rng = np.random.default_rng(0)
    for count, extent, height in ((60000, 12., 6.), (4000, 40., 1.), (30, 5000., 1.)):
        stored = np.c_[rng.uniform(-extent, extent, (count, 2)),
                       rng.uniform(-1, height, count)].astype('f4')
        state = rng.integers(0, 4, count).astype('u1')
        lo, hi = np.array([-extent, -.9 * extent]), np.array([.8 * extent, extent])
        native = _core.GroundPoints(check.GROUND_COLUMN_M, check.GROUND_BAND_M)
        lowest = _core.LowestPoints(check.GROUND_COLUMN_M, check.GROUND_BAND_M)
        for part in np.array_split(np.arange(count), 7):
            native.add(stored[part], state[part], lo, hi)
            lowest.add(stored[part])
        native.index(check.GROUND_RADIUS_M)
        held = stored[np.isin(state, (0, 3))].astype(float)
        held = held[check._inside(held, lo, hi)]
        ground = held[check.ground_points(held)]
        assert len(native) == len(ground) > 0
        assert np.array_equal(lowest.ground(stored), check.ground_points(stored.astype(float)))
        asked = np.r_[np.c_[rng.uniform(-1.2 * extent, 1.2 * extent, (3000, 2)),
                            rng.uniform(-4, 4, 3000)], ground[:50] + [.05, 0., .1]]
        found = native.differences(asked, check.GROUND_NEIGHBOURS, check.LEVEL_GAP_M)
        np.testing.assert_array_equal(found, check._tree_differences(ground, asked))
        assert np.isfinite(found).any() and np.isnan(found).any()
        # Fewer neighbours than there are: the nearest.
        few = native.differences(asked, 2, check.LEVEL_GAP_M)
        from scipy.spatial import cKDTree
        distance, index = cKDTree(ground[:, :2]).query(
            asked[:, :2], k=2, distance_upper_bound=check.GROUND_RADIUS_M)
        dz = np.where(np.isfinite(distance), asked[:, 2:] -
                      np.r_[ground[:, 2], np.nan][index], np.inf)
        dz = dz[np.arange(len(dz)), np.argmin(np.abs(dz), axis=1)]
        np.testing.assert_array_equal(few, np.where(np.abs(dz) < check.LEVEL_GAP_M, dz, np.nan))
    nothing = _core.GroundPoints(1., .3)
    nothing.index(.3)
    assert len(nothing) == 0 and np.isnan(nothing.differences(asked, 64, 2.)).all()


def test_ground_differences_compare_where_the_paths_do_not_overlap() -> None:
    from lidarslam.height_check import (MIN_COMPARED, SHORT_OVERLAP, fit_correction,
                                        ground_differences)
    rng = np.random.default_rng(0)
    # Stored ground: a flat street, z = 0, 0-100 m along x, driven along y = 0.
    stored = np.c_[rng.uniform(0, 100, 200000), rng.uniform(-10, 10, 200000), np.zeros(200000)]
    # The update drives along y = 8 (no path within 1.5 m of the stored one), 0.5 m too high.
    poses = np.repeat(np.eye(4)[None], SHORT_OVERLAP + 10, axis=0)
    poses[:, 0, 3] = np.linspace(2, 98, len(poses))
    poses[:, 1, 3], poses[:, 2, 3] = 8.0, 0.5 + 1.8
    owner = np.repeat(np.arange(len(poses)), 400)
    update = poses[owner, :3, 3] + np.c_[rng.uniform(-3, 3, (len(owner), 2)),
                                         -np.full(len(owner), 1.8)]
    ground = ground_differences(stored, update, owner, poses)
    assert len(ground) == len(poses)
    d, index = ground.differences(poses)
    assert np.allclose(d, 0.5, atol=1e-6) and list(index) == list(range(len(poses)))
    # The point moves with its submap: lowered by 0.5 m, it is level.
    lowered, _ = ground.differences(poses, lowering=np.full(len(poses), .5))
    assert np.allclose(lowered, 0, atol=1e-6)
    path = np.c_[np.linspace(0, 100, 50), np.zeros(50), np.full(50, 1.8)]
    assert fit_correction(path, poses[:, :3, 3]) is None  # the paths alone compare nothing
    fit = fit_correction(path, poses[:, :3, 3], (ground, poses))
    assert fit['compared_submaps'] >= MIN_COMPARED
    assert abs(fit['offset_m'] - 0.5) < 0.02 and fit['p95_abs_dz_after_m'] < 0.02
    # Ground two levels apart (a bridge over the street) is not compared.
    far = ground_differences(stored - [0, 0, 3.0], update, owner, poses)
    assert len(far) == 0
    # Walls and trees stand at every height: ground 1.5 m off still finds stored points at its
    # height, but compares with the stored ground only.
    clutter = np.c_[rng.uniform(0, 100, 200000), rng.uniform(-10, 10, 200000),
                    rng.uniform(0.5, 4, 200000)]
    off = update + [0, 0, 1.0]
    cluttered = ground_differences(np.r_[stored, clutter], off, owner, poses)
    d, _ = cluttered.differences(poses)
    assert len(cluttered) == len(poses) and np.allclose(d, 1.5, atol=1e-6)
