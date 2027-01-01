"""The persistent layer of a map store: one vote per session (lidarslam.persistence)."""

from __future__ import annotations

from pathlib import Path

import numpy as np
import pytest

pytest.importorskip('lidarslam')
core = pytest.importorskip('lidarslam._core')
if not hasattr(core, 'store_points'):
    pytest.skip('lidarslam built without the map store', allow_module_level=True)

from lidarslam import persistence  # noqa: E402
from lidarslam.persistence import PERSISTENT, TRANSIENT, UNDECIDED, classify  # noqa: E402


def _masks(*votes: str) -> tuple[np.ndarray, np.ndarray]:
    """Vote masks from strings, one character per session: o occupied, f free, - no vote."""
    return tuple(np.array([sum(1 << i for i, vote in enumerate(voxel) if vote == kind)
                           for voxel in votes], dtype=np.uint64) for kind in 'of')


def test_a_session_that_did_not_look_does_not_vote() -> None:
    occupied, free = _masks('o', 'o-----', 'oo----', 'of----', 'o-fff-', 'ooof--')
    assert classify(occupied, free).tolist() == [
        UNDECIDED, UNDECIDED, PERSISTENT, TRANSIENT, TRANSIENT, PERSISTENT]
    assert classify(occupied, free, min_share=0.5).tolist()[3] == PERSISTENT


def test_only_the_latest_votes_count_when_asked() -> None:
    # A wall built after five sessions, and one taken down after five.
    occupied, free = _masks('fffff-ooo', 'ooooo-fff')
    assert classify(occupied, free, min_share=0.5).tolist() == [TRANSIENT, PERSISTENT]
    assert classify(occupied, free, latest_votes=3).tolist() == [PERSISTENT, TRANSIENT]


def test_the_latest_votes_of_a_full_mask() -> None:
    masks = np.array([0, 1, 2**64 - 1, 1 << 63, 0b101101], dtype=np.uint64)
    assert persistence._latest(masks, 2).tolist() == [0, 1, 3 << 62, 1 << 63, 0b101000]
    assert persistence._count(masks).tolist() == [0, 1, 64, 1, 4]


class _Matcher:
    def __init__(self, directories, *_):
        self.directories = directories

    def session_poses(self):
        """Ten submaps per session, 1 m apart along y."""
        poses = np.tile(np.eye(4), (10, 1, 1))
        poses[:, 1, 3] = np.arange(10.0)
        return [list(poses) for _ in self.directories]


class _Store:
    """A store of ``count`` sessions without files."""

    def __init__(self, count: int):
        self.map_sessions = [{'id': f'{i:04d}', 'submaps': 10} for i in range(count)]

    def session_dir(self, session_id: str) -> Path:
        return Path('/nowhere') / session_id

    def _aligned_sessions(self):
        return [(str(self.session_dir(e['id'])), np.eye(4)) for e in self.map_sessions]


def _points(sessions: list[np.ndarray]) -> dict[str, np.ndarray]:
    """Store points: every one of the ten submaps of a session holds all its points."""
    xyz = np.concatenate([np.tile(p, (10, 1)) for p in sessions]).astype('f4')
    return {'xyz': xyz, 'voxel': np.floor(xyz / persistence.VOXEL_M).astype(np.int32),
            'session': np.concatenate([np.full(10 * len(p), i) for i, p in enumerate(sessions)]),
            'submap': np.concatenate([np.repeat(np.arange(10), len(p)) for p in sessions]),
            'state': np.zeros(len(xyz), dtype=np.uint8)}


def test_earlier_sessions_vote_on_a_later_one(monkeypatch: pytest.MonkeyPatch) -> None:
    y, z = np.meshgrid(np.arange(0.07, 9.0, 0.15), np.arange(0.07, 2.0, 0.15))
    wall = np.c_[np.full(y.size, 10.02), y.ravel(), z.ravel()]
    # In the last session a car stands between the sensor and the wall.
    car = np.c_[np.full(60, 5.02), np.tile(np.arange(3.07, 4.5, 0.15), 6),
                np.repeat(np.arange(0.07, 0.95, 0.15), 10)]
    sessions = [wall, wall, wall, np.concatenate([wall, car])]
    points = _points(sessions)

    class Evidence:
        """The removal rule for the voxels of the traced sessions, without their files."""

        def __init__(self, directories, poses):
            self.voxels = [np.unique(np.floor(sessions[int(Path(d).name)] / 0.15).astype(int),
                                     axis=0) for d in directories]
            self.misses = [np.zeros(len(v), dtype=int) for v in self.voxels]

        def observe(self, origin, endpoints):
            for voxels, misses in zip(self.voxels, self.misses):
                centers = (voxels + 0.5) * 0.15
                # The wall is at x = 10: the ray through a voxel nearer than it ends on it.
                ahead = centers[:, 0] < 9.0
                scale = (10.02 - origin[0]) / (centers[:, 0] - origin[0])
                end = origin + (centers - origin) * scale[:, None]
                misses += ahead & persistence._near(np.asarray(endpoints, float), end, 0.15)

        def rows(self):
            # The submap at the origin has the identity pose: local voxels are the store's.
            return np.concatenate([np.c_[np.full(len(v), i), np.zeros(len(v), int), v,
                                         np.zeros(len(v), int), m, np.ones(len(v), int),
                                         np.where(m >= 6, 2, 0)]
                                   for i, (v, m) in enumerate(zip(self.voxels, self.misses))])

    monkeypatch.setattr(persistence._core, 'StoreRelocalizer', _Matcher)
    monkeypatch.setattr(persistence._core, 'MapChangeEvidence', Evidence)
    counted = persistence.votes(_Store(4), points=points)
    voxels = (persistence._voxels(counted['keys']) + 0.5) * 0.15
    kind = classify(counted['occupied'], counted['free'])
    of_wall = voxels[:, 0] > 9.0
    assert np.all(kind[of_wall] == PERSISTENT)
    assert np.all(counted['occupied'][of_wall] == 0b1111)
    assert np.all(counted['occupied'][~of_wall] == 0b1000)
    assert np.mean(kind[~of_wall] == TRANSIENT) > 0.9


def test_the_layer_of_a_store(tmp_path: Path) -> None:
    from lidarslam import live
    from lidarslam.store import Store
    from test_python_mapping import ODOMETRY_PARAMS
    from test_python_odometry import _write_log
    from test_python_store import BACKEND_PARAMS, _bundle_files

    _write_log(tmp_path / 'log')
    prior = [0.05, 0, 0, 0, 0, 0, 1]
    for name in ('base', 'again'):
        live.replay(tmp_path / 'log', ODOMETRY_PARAMS, BACKEND_PARAMS, tmp_path / name,
                    store=tmp_path / 'store', detect_changes=True,
                    **({} if name == 'base' else {'initial_pose': prior}))
    store = Store.open(tmp_path / 'store')
    voxels, summary = persistence.transient_voxels(store)
    # The room did not change: nothing is transient, and the layer is the live map.
    assert len(voxels) == 0 and summary['persistent'] > 0.9 * summary['live_voxels']
    exported = store.export(tmp_path / 'layer', layer='persistent')
    assert _bundle_files(exported) == _bundle_files(store.export(tmp_path / 'live_map'))
    with pytest.raises(ValueError, match='output directory'):
        store.export(layer='persistent')
    with pytest.raises(ValueError, match='layer'):
        store.export(tmp_path / 'x', layer='meta')
