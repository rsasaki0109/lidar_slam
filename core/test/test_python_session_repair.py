"""Bringing a misplaced session back onto the store (lidarslam.session_repair)."""

from __future__ import annotations

import json
from pathlib import Path

import numpy as np
import pytest

lidarslam = pytest.importorskip('lidarslam')
core = pytest.importorskip('lidarslam._core')
if not hasattr(core, 'StoreRelocalizer'):
    pytest.skip('lidarslam built without the map store', allow_module_level=True)

from lidarslam import session_repair  # noqa: E402
from lidarslam.store import Store  # noqa: E402

SHIFT_M = 0.6


def _cells(*offsets: float, points: int = 500) -> dict:
    return {(i, 0): (offset, 0.0, points) for i, offset in enumerate(offsets)}


def test_a_session_is_off_when_enough_of_its_cells_are() -> None:
    assert session_repair.is_off(_cells(*[1.5] * 3, *[0.1] * 7))
    assert not session_repair.is_off(_cells(*[1.5] * 2, *[0.1] * 8))
    # Cells with little structure say nothing.
    assert not session_repair.is_off(_cells(*[1.5] * 10, points=150))
    assert not session_repair.is_off({})


def test_a_slow_drift_is_off_where_the_map_fits_together() -> None:
    drifted = _cells(*[0.7] * 4, *[0.1] * 6)
    assert session_repair.is_off(drifted, lambda: 0.1)
    # A map whose own sessions lie 0.3 m apart does not tell it from another of them.
    assert not session_repair.is_off(drifted, lambda: 0.3)
    assert not session_repair.is_off(_cells(*[0.7] * 2, *[0.1] * 8), lambda: 0.1)

    def unused():
        raise AssertionError('measured although it cannot matter')
    assert not session_repair.is_off(_cells(*[0.4] * 10), unused)
    assert session_repair.is_off(_cells(*[1.5] * 10), unused)


def test_a_placement_must_be_better_in_the_median_and_in_the_mean() -> None:
    before = _cells(*[0.5] * 12)
    assert session_repair.is_better(before, _cells(*[0.1] * 12))
    assert not session_repair.is_better(before, _cells(*[0.48] * 12))
    # Most of it fits, but the rest was pulled away: the median alone would take it.
    assert not session_repair.is_better(before, _cells(*[0.1] * 9, *[2.5] * 3))
    # A few cells pulled in, the rest worse: the mean alone would take it.
    assert not session_repair.is_better(_cells(*[0.2] * 9, *[3.0] * 3),
                                        _cells(*[0.3] * 9, *[0.1] * 3))
    assert not session_repair.is_better(_cells(*[0.5] * 9), _cells(*[0.1] * 9))


def test_a_repair_moves_across_and_turns_but_keeps_heights_and_tilts() -> None:
    from scipy.spatial.transform import Rotation
    start = np.tile(np.eye(4), (3, 1, 1))
    start[:, :3, :3] = Rotation.from_euler('ZYX', [[20, 3, -2], [170, -5, 1], [-90, 0, 4]],
                                           degrees=True).as_matrix()
    start[:, :3, 3] = [[1, 2, 3], [4, 5, 6], [7, 8, 9]]
    wanted = start.copy()
    turn = Rotation.from_euler('z', [[10], [15], [-3]], degrees=True).as_matrix()
    wanted[:, :3, :3] = turn @ start[:, :3, :3]
    wanted[:, :2, 3] += [0.5, -0.4]
    np.testing.assert_allclose(session_repair._level(wanted, start), wanted, atol=1e-12)
    swung = wanted.copy()
    swung[:, 2, 3] += 2.0
    swung[:, :3, :3] = Rotation.from_euler('x', 2, degrees=True).as_matrix() @ swung[:, :3, :3]
    kept = session_repair._level(swung, start)
    np.testing.assert_allclose(kept[:, :3, 3], wanted[:, :3, 3], atol=1e-12)
    np.testing.assert_allclose(kept[:, :3, :3], wanted[:, :3, :3], atol=2e-3)


@pytest.fixture(scope='module')
def two_sessions(tmp_path_factory) -> Path:
    from lidarslam import live
    from test_python_mapping import ODOMETRY_PARAMS
    from test_python_odometry import _write_log
    from test_python_store import BACKEND_PARAMS
    path = tmp_path_factory.mktemp('repair')
    _write_log(path / 'log')
    for name in ('base', 'again'):
        live.replay(path / 'log', ODOMETRY_PARAMS, BACKEND_PARAMS, path / name,
                    store=path / 'store', detect_changes=True,
                    **({} if name == 'base' else {'initial_pose': [0.05, 0, 0, 0, 0, 0, 1]}))
    return path / 'store'


@pytest.fixture
def shifted(two_sessions: Path, tmp_path: Path, monkeypatch) -> tuple[Path, np.ndarray]:
    """The store with its second session placed SHIFT_M off, and where it was. The room is one
    cell: the offsets are those of the session's mean point instead of the NDT's."""
    import shutil
    from lidarslam.height_check import submap_poses
    path = tmp_path / 'store'
    shutil.copytree(two_sessions, path)
    store = Store.open(path)
    directories = [store.session_dir(e['id']) for e in store.sessions]
    transforms = [e.get('store_from_session', np.eye(4)) for e in store.sessions]
    placed = submap_poses(directories, transforms)[1]
    true_x = core.store_points([str(directories[1])], transforms=[transforms[1]],
                               optimized_poses=[list(placed)])['xyz'][:, 0].mean()
    moved = placed.copy()
    moved[:, 0, 3] += SHIFT_M
    np.save(directories[1] / 'store_submap_poses.npy', moved)
    # Three times the distance: past the 1 m that calls a session off.
    monkeypatch.setattr(
        session_repair.StructureMap, 'offsets',
        lambda self, after, cell_m: _cells(
            *[3 * abs(after['xyz'][:, 0].mean() - true_x)] * 12))
    monkeypatch.setitem(session_repair.DEFAULTS, 'stride', 1)
    return path, placed


def test_a_misplaced_session_is_replaced_by_an_aligned_one(shifted) -> None:
    path, placed = shifted
    store = Store.open(path)
    old = store.session_dir('0001')
    files = {p.name: p.read_bytes() for p in old.iterdir()}
    result = session_repair.repair(store)
    assert result['off'] and result['repaired'] and not result['still_off']
    assert result['max_moved_m'] == pytest.approx(SHIFT_M, abs=0.1)

    store = Store.open(path)
    assert [e['id'] for e in store.sessions] == ['0000', '0002']
    entry = store.sessions[-1]
    assert entry['repair']['repaired_from'] == '0001'
    # What it saw through, it saw from the wrong place.
    assert entry['map_change_evidence'] is False
    assert not (store.session_dir('0002') / 'map_change_evidence.npz').exists()
    poses = np.load(store.session_dir('0002') / 'store_submap_poses.npy')
    assert np.linalg.norm(poses[:, :2, 3] - placed[:, :2, 3], axis=1).max() < 0.1
    np.testing.assert_array_equal(poses[:, 2, 3], placed[:, 2, 3])
    # The session it was made from is as it was.
    assert {p.name: p.read_bytes() for p in old.iterdir()} == files
    assert set(np.unique(store.points()['session'])) == {0, 1}
    # It fits now: a second repair leaves it alone.
    again = session_repair.repair(store)
    assert not again['off'] and not again['repaired']
    assert store.rollback()['id'] == '0002'


def test_a_refused_alignment_changes_nothing(shifted, monkeypatch) -> None:
    path, _ = shifted
    index = (path / 'store.json').read_bytes()
    monkeypatch.setattr(session_repair._Aligner, 'round', lambda self, poses: (
        poses + np.array([[0, 0, 0, .3], [0] * 4, [0] * 4, [0] * 4]), 5))
    result = session_repair.repair(Store.open(path))
    assert result['off'] and not result['repaired'] and len(result['rounds']) == 3
    assert (path / 'store.json').read_bytes() == index
    assert sorted(p.name for p in (path / 'sessions').iterdir()) == ['0000', '0001']


def test_a_store_that_changed_meanwhile_is_left_alone(shifted, monkeypatch) -> None:
    path, _ = shifted
    write = session_repair._write

    def write_late(*args):
        Store.open(path).rollback()
        return write(*args)
    monkeypatch.setattr(session_repair, '_write', write_late)
    with pytest.raises(ValueError, match='meantime'):
        session_repair.repair(Store.open(path))
    assert [e['id'] for e in Store.open(path).sessions] == ['0000']
    assert not (path / 'sessions' / '0002').exists()


def test_what_cannot_be_repaired_is_refused(two_sessions: Path, tmp_path: Path, capsys) -> None:
    import shutil
    from lidarslam.__main__ import main
    path = tmp_path / 'store'
    shutil.copytree(two_sessions, path)
    assert main(['store', 'repair', str(path)]) == 0
    assert json.loads(capsys.readouterr().out)['repaired'] is False
    index = json.loads((path / 'store.json').read_text())
    index['sessions'][1]['driven_submaps'] = 9
    (path / 'store.json').write_text(json.dumps(index))
    with pytest.raises(SystemExit, match='already showed'):
        main(['store', 'repair', str(path)])
    del index['sessions'][1]['store_from_session']
    index['sessions'].append(index['sessions'][0] | {'id': '0002', 'store_from_session':
                                                     np.eye(4).tolist()})
    index['sessions'][1], index['sessions'][2] = index['sessions'][2], index['sessions'][1]
    (path / 'store.json').write_text(json.dumps(index))
    with pytest.raises(SystemExit, match='never anchored'):
        main(['store', 'repair', str(path)])
    index['sessions'] = index['sessions'][:1]
    (path / 'store.json').write_text(json.dumps(index))
    with pytest.raises(SystemExit, match='no session to compare'):
        main(['store', 'repair', str(path)])
