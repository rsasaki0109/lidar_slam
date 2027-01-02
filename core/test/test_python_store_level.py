"""The vertical of a session from its IMU (lidarslam.store_level)."""

from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

pytest.importorskip('lidarslam._core')
from lidarslam import live, store_level  # noqa: E402
from lidarslam.store import Store  # noqa: E402
from test_python_store import BACKEND_PARAMS, _write_log, ODOMETRY_PARAMS  # noqa: E402

Z = np.array([0., 0., 1.])
MOUNT = Rotation.from_euler('xyz', [180., 0., 30.], degrees=True)
IMU2BASE = [*MOUNT.as_quat(), 0.1, -0.2, 0.3]


def recording(tilt_deg, seconds=120., bias=(0.15, -0.1, 0.05), drift_deg=0.0, scale=1.0):
    """A robot that drives a figure of eight and sways: the odometry in a tilted frame, the IMU."""
    rng = np.random.default_rng(3)
    t = np.arange(0., seconds, 0.01)
    w = 2 * np.pi / 40.
    p = np.stack([15 * np.sin(w * t), 7 * np.sin(2 * w * t), 0.05 * np.sin(5 * t)], axis=1)
    v = np.gradient(p, t, axis=0)
    yaw = np.unwrap(np.arctan2(v[:, 1], v[:, 0]))
    body = Rotation.from_euler('ZYX', np.stack(
        [yaw, 0.05 * np.sin(3 * t), 0.05 * np.cos(2.3 * t)], axis=1))
    at = p + body.apply(IMU2BASE[4:])
    a = np.gradient(np.gradient(at, t, axis=0), t, axis=0)
    force = (body * MOUNT).inv().apply(a + [0., 0., 9.81]) + bias + rng.normal(0, 0.3, (len(t), 3))
    tilts = np.radians(np.linspace(tilt_deg, tilt_deg + drift_deg, len(t)))
    frame = Rotation.from_rotvec(np.outer(tilts, [0.6, 0.8, 0.]))
    pose = np.c_[t, frame.apply(p), (frame * body).as_quat()][::10]
    return pose, np.c_[t, force / scale], frame.mean().apply(Z)


@pytest.mark.parametrize('scale', [1.0, 9.81])
def test_the_vertical_of_a_tilted_frame_is_found_with_a_biased_imu(scale) -> None:
    odometry, samples, up = recording(6., scale=scale)
    result = store_level.estimate(odometry, samples, IMU2BASE)
    assert store_level.angle_deg(np.array(result['up']), up) < 0.15
    assert abs(result['tilt_deg'] - 6.) < 0.15 and result['halves_deg'] < 0.5
    transform = store_level.level(result['up'], odometry, odometry)
    assert store_level.angle_deg(transform[:3, :3] @ up, Z) < 0.15
    np.testing.assert_allclose(transform[:3, :3] @ transform[:3, :3].T, np.eye(3), atol=1e-12)
    # The map is where the backend put the submaps, which may have turned.
    turned = Rotation.from_euler('xyz', [2., -3., 10.], degrees=True)
    moved = np.c_[odometry[:, 0], turned.apply(odometry[:, 1:4]),
                  (turned * Rotation.from_quat(odometry[:, 4:])).as_quat()]
    transform = store_level.level(result['up'], odometry, moved)
    assert store_level.angle_deg(transform[:3, :3] @ turned.apply(up), Z) < 0.15


def test_no_vertical_where_it_is_not_to_be_trusted() -> None:
    odometry, samples, _ = recording(6.)

    def reason(*args):
        result = store_level.estimate(*args)
        assert result['up'] is None
        return result['reason']
    assert 'shorter' in reason(odometry[:300], samples, IMU2BASE)
    assert 'no IMU' in reason(odometry, samples[:0], IMU2BASE)
    assert 'neither' in reason(odometry, samples * [1., 3., 3., 3.], IMU2BASE)
    assert 'covers' in reason(odometry, samples[(samples[:, 0] // 20) % 2 == 0], IMU2BASE)
    # A mounting that is wrong by half a turn, and one by 15 degrees.
    assert 'mounting' in reason(odometry, samples, [0., 0., 0., 1., 0., 0., 0.])
    wrong = MOUNT * Rotation.from_euler('x', 15., degrees=True)
    assert 'bias' in reason(odometry, samples, [*wrong.as_quat(), 0.1, -0.2, 0.3])
    # The attitude drifts by more than the frame is tilted in the mean.
    bent = recording(-3., drift_deg=6.)
    assert 'halves' in reason(bent[0], bent[1], IMU2BASE)


def test_the_accelerometer_is_kept_as_means() -> None:
    kept = store_level.Accelerometer()
    assert kept.samples().shape == (0, 4)
    for k in range(100):  # 200 Hz
        ns = 5_000_000 * k
        vector = (1., 0., float(k)) if k % 2 else SimpleNamespace(x=1., y=0., z=float(k))
        kept.add(SimpleNamespace(header=SimpleNamespace(stamp=SimpleNamespace(
            sec=1_700_000_000 + ns // 10**9, nanosec=ns % 10**9)), linear_acceleration=vector))
    rows = kept.samples()
    assert rows.shape == (25, 4)
    np.testing.assert_allclose(rows[0, 1:], [1., 0., 1.5])
    np.testing.assert_allclose(np.diff(rows[:, 0]), 0.02, atol=1e-6)


def test_a_store_starts_level_and_later_sessions_share_its_frame(tmp_path: Path,
                                                                 monkeypatch) -> None:
    log = tmp_path / 'log'
    _write_log(log)
    turn = np.eye(4)
    turn[:3, :3] = Rotation.from_euler('y', 5., degrees=True).as_matrix()
    seen = []

    def from_run(out, samples, imu2base):
        seen.append(len(samples))
        return turn, {'levelled': True, 'tilt_deg': 5.0}
    plain = live.replay(log, ODOMETRY_PARAMS, BACKEND_PARAMS, tmp_path / 'plain',
                        store=tmp_path / 'plain_store')
    assert 'store_level' not in plain and 'store_from_session' not in plain
    monkeypatch.setattr(store_level, 'from_run', from_run)
    path = tmp_path / 'store'
    first = live.replay(log, ODOMETRY_PARAMS, BACKEND_PARAMS, tmp_path / 'first', store=path,
                        level_first=True)
    assert first['store_level']['levelled'] and seen and seen[0] > 10
    store = Store.open(path)
    np.testing.assert_allclose(store.sessions[0]['store_from_session'], turn)
    expected = Store.open(tmp_path / 'plain_store').points()['xyz'] @ turn[:3, :3].T
    np.testing.assert_allclose(store.points()['xyz'], expected, atol=1e-3)
    live_poses = np.loadtxt(tmp_path / 'first' / 'trajectory_live.tum')
    committed = np.loadtxt(tmp_path / 'first' / 'trajectory_committed.tum')
    np.testing.assert_allclose(committed[:, 1:4], live_poses[:, 1:4] @ turn[:3, :3].T, atol=0.05)
    later = live.replay(log, ODOMETRY_PARAMS, BACKEND_PARAMS, tmp_path / 'later', store=path,
                        level_first=True, start_near_first_submap=True)
    assert len(seen) == 1 and 'store_level' not in later
    placed = np.array(later['store_from_session'])
    np.testing.assert_allclose(placed[:3, :3], turn[:3, :3], atol=0.01)


def test_a_session_too_short_to_tell_starts_the_store_as_it_is(tmp_path: Path) -> None:
    log = tmp_path / 'log'
    _write_log(log)
    summary = live.replay(log, ODOMETRY_PARAMS, BACKEND_PARAMS, tmp_path / 'run',
                          store=tmp_path / 'store', level_first=True)
    assert not summary['store_level']['levelled'] and 'shorter' in summary['store_level']['reason']
    assert 'store_from_session' not in Store.open(tmp_path / 'store').sessions[0]
