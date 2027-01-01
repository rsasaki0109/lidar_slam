"""lidarslam odometry without ROS 2 on a synthetic log (CI smoke test).

A static sensor inside a box room: 3 s of 200 Hz IMU (gravity only) and 10 Hz LiDAR scans with
per-point times. The odometry must run end to end and stay near the origin. Byte identity with
the ROS 2 node is checked on real logs (docs/roadmap/ros-free-core-2026-11.md), not here.
"""

from __future__ import annotations

from pathlib import Path
from typing import Any

import pytest

lidarslam = pytest.importorskip('lidarslam')
import numpy as np  # noqa: E402
core = pytest.importorskip('lidarslam._core')
if not hasattr(core, 'OdometryDriver'):
    pytest.skip('lidarslam built without the frontend', allow_module_level=True)

from lidarslam.odometry import load_parameters, run  # noqa: E402
from rosbags.rosbag2 import StoragePlugin, Writer  # noqa: E402
from rosbags.typesys import Stores, get_typestore  # noqa: E402

TS = get_typestore(Stores.ROS2_JAZZY)
M = TS.types


def _room_points(rng: np.random.Generator, n: int = 6000) -> np.ndarray:
    """Points on the walls, floor and ceiling of an 8 x 6 x 3 m room, plus a few boxes."""
    half = np.array([4.0, 3.0, 1.5])
    pts = rng.uniform(-half, half, size=(n, 3))
    axis = rng.integers(0, 3, size=n)
    sign = rng.choice([-1.0, 1.0], size=n)
    pts[np.arange(n), axis] = sign * half[axis]
    boxes = rng.uniform([-3, -2, -1.5], [3, 2, 0.0], size=(800, 3))
    boxes[:, 0] = np.round(boxes[:, 0])  # vertical planes at integer x
    return np.vstack([pts, boxes]).astype(np.float32)


def _write_log(path: Path) -> None:
    rng = np.random.default_rng(7)
    room = _room_points(rng)
    header = M['std_msgs/msg/Header']
    time = M['builtin_interfaces/msg/Time']
    pf = M['sensor_msgs/msg/PointField']
    fields = [pf(name='x', offset=0, datatype=7, count=1), pf(name='y', offset=4, datatype=7, count=1),
              pf(name='z', offset=8, datatype=7, count=1), pf(name='t', offset=12, datatype=7, count=1)]
    v3, q = M['geometry_msgs/msg/Vector3'], M['geometry_msgs/msg/Quaternion']
    start = 1_700_000_000 * 10**9
    with Writer(path, version=8, storage_plugin=StoragePlugin.MCAP) as writer:
        lidar = writer.add_connection('/points', 'sensor_msgs/msg/PointCloud2', typestore=TS)
        imu = writer.add_connection('/imu', 'sensor_msgs/msg/Imu', typestore=TS)
        events = [(start + k * 5_000_000, 'imu') for k in range(600)]
        events += [(start + 100_000_000 + k * 100_000_000, 'lidar') for k in range(28)]
        for stamp, kind in sorted(events):
            sec, nsec = divmod(stamp, 10**9)
            hdr = header(stamp=time(sec=sec, nanosec=nsec), frame_id=kind)
            if kind == 'imu':
                msg = M['sensor_msgs/msg/Imu'](
                    header=hdr, orientation=q(x=0.0, y=0.0, z=0.0, w=1.0),
                    orientation_covariance=np.zeros(9),
                    angular_velocity=v3(x=0.0, y=0.0, z=0.0), angular_velocity_covariance=np.zeros(9),
                    linear_acceleration=v3(x=0.0, y=0.0, z=9.81),
                    linear_acceleration_covariance=np.zeros(9))
                writer.write(imu, stamp, TS.serialize_cdr(msg, 'sensor_msgs/msg/Imu'))
            else:
                pts = room + rng.normal(0.0, 0.005, size=room.shape).astype(np.float32)
                rec = np.zeros(len(pts), dtype=[('x', '<f4'), ('y', '<f4'), ('z', '<f4'), ('t', '<f4')])
                rec['x'], rec['y'], rec['z'] = pts[:, 0], pts[:, 1], pts[:, 2]
                rec['t'] = np.linspace(-0.1, 0.0, len(pts), dtype=np.float32)  # relative, scan ends at stamp
                msg = M['sensor_msgs/msg/PointCloud2'](
                    header=hdr, height=1, width=len(pts), fields=fields, is_bigendian=False,
                    point_step=16, row_step=16 * len(pts), data=rec.view(np.uint8).copy(), is_dense=True)
                writer.write(lidar, stamp, TS.serialize_cdr(msg, 'sensor_msgs/msg/PointCloud2'))


def test_static_room(tmp_path: Path) -> None:
    log = tmp_path / 'log'
    _write_log(log)
    params_file = tmp_path / 'params.yaml'
    params_file.write_text(
        '/**:\n'
        '  ros__parameters:\n'
        '    imu_topic: /imu\n'
        '    lidar_topic: /points\n'
        '    base_frame: base_link\n'
        '    extrinsic_imu2base_quat_xyzw_xyz: [0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0]\n'
        '    extrinsic_lidar2base_quat_xyzw_xyz: [0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0]\n'
        '    voxel_size: 0.25\n'
        '    lidar_timestamps:\n'
        '      force_relative: true\n',
        encoding='utf-8')
    params = load_parameters(params_file)
    assert params['lidar_timestamps.force_relative'] is True
    summary = run(log, params, tmp_path / 'out')
    assert summary['lidar_messages'] == 28 and summary['imu_messages'] == 600
    poses = np.loadtxt(summary['tum'])
    assert len(poses) >= 20
    assert np.abs(poses[:, 1:4]).max() < 0.05  # a static sensor stays put


def _drive_with_times(tmp_path: Path, late: set) -> Any:
    """Drives the room log without a timestamp setting; no point of ``late`` scans is near the
    stamp."""
    from lidarslam import _core
    from lidarslam.io import SensorLog

    log = tmp_path / 'log'
    _write_log(log)
    identity = [0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0]
    driver = _core.OdometryDriver({
        'imu_topic': '/imu', 'lidar_topic': '/points', 'base_frame': 'base_link',
        'extrinsic_imu2base_quat_xyzw_xyz': identity,
        'extrinsic_lidar2base_quat_xyzw_xyz': identity, 'voxel_size': 0.25}, 10)
    count, outputs = 0, []
    with SensorLog(log) as reader:
        for record in reader.records(['/points', '/imu']):
            if record.topic == '/imu':
                driver.add_imu(record.message)
            else:
                cloud = record.message
                if count in late:
                    points = np.frombuffer(bytes(cloud.data), np.float32).reshape(-1, 4).copy()
                    points[:, 3] -= 0.05
                    cloud.data = points.tobytes()
                count += 1
                driver.add_lidar(cloud)
            outputs += driver.take_outputs()
    return driver, outputs


def test_one_odd_scan_does_not_end_the_run(tmp_path: Path) -> None:
    driver, outputs = _drive_with_times(tmp_path, {12})
    assert driver.refused_lidar_frames == 1
    assert len(outputs) >= 20
    assert max(np.abs(o['pose'][:3]).max() for o in outputs) < 0.05


def test_scan_times_that_never_fit_are_an_error(tmp_path: Path) -> None:
    with pytest.raises(RuntimeError, match='TimestampProcessingConfig'):
        _drive_with_times(tmp_path, {0})


def test_scan_times_that_stop_fitting_are_an_error(tmp_path: Path) -> None:
    with pytest.raises(RuntimeError, match='TimestampProcessingConfig'):
        _drive_with_times(tmp_path, set(range(5, 28)))


def test_twist_covariance_scale(tmp_path: Path) -> None:
    from lidarslam.mapping import odometry_message
    from lidarslam.odometry import drive

    log = tmp_path / 'log'
    _write_log(log)
    identity = [0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0]
    base = {'imu_topic': '/imu', 'lidar_topic': '/points', 'base_frame': 'base_link',
            'extrinsic_imu2base_quat_xyzw_xyz': identity,
            'extrinsic_lidar2base_quat_xyzw_xyz': identity,
            'voxel_size': 0.25, 'lidar_timestamps.force_relative': True}

    def outputs(**extra):
        kept = []
        drive(log, {**base, **extra}, lambda output, _state: kept.append(output))
        return kept

    off = outputs(point_to_plane_diagnostics=True, twist_covariance_scale=0.0)
    on = outputs(point_to_plane_diagnostics=True, twist_covariance_scale=1e-5)
    assert all(not np.any(o['twist_covariance']) for o in off)
    assert [o['pose'] for o in on] == [o['pose'] for o in off]
    assert [o['pose_covariance'] for o in on] == [o['pose_covariance'] for o in off]
    # Base = sensor and it never turns, so the twist covariance is 1e-5 / dt^2 times the pose's.
    last = on[-1]
    np.testing.assert_allclose(last['twist_covariance'],
                               np.array(last['pose_covariance']) * 1e-5 / 0.1 ** 2,
                               rtol=0.05, atol=1e-4)
    assert odometry_message(last, 'odom', 'base_link').twist_covariance == last['twist_covariance']
    # By default it is never zero: 1e-4 H^-1 with the diagnostics, one fixed value without.
    default = outputs(point_to_plane_diagnostics=True)[-1]
    np.testing.assert_allclose(default['twist_covariance'],
                               np.array(last['twist_covariance']) * 10.0, rtol=1e-6)
    fixed = outputs()
    assert [o['pose'] for o in fixed] == [o['pose'] for o in off]
    np.testing.assert_allclose(np.reshape(fixed[-1]['twist_covariance'], (6, 6)),
                               np.diag([0.04] * 3 + [1e-4] * 3))
    chosen = outputs(twist_stddev_linear=0.5, twist_stddev_angular=0.1)[-1]
    np.testing.assert_allclose(np.diag(np.reshape(chosen['twist_covariance'], (6, 6))),
                               [0.25] * 3 + [0.01] * 3)
    with pytest.raises(ValueError, match='twist_stddev_linear'):
        core.OdometryDriver({**base, 'twist_stddev_linear': -1.0}, 10)


def test_bad_parameter_type_is_reported(tmp_path: Path) -> None:
    with pytest.raises(TypeError, match='voxel_size'):
        core.OdometryDriver({'imu_topic': '/imu', 'lidar_topic': '/points', 'base_frame': 'b',
                             'voxel_size': 'large'}, 10)
    with pytest.raises(KeyError, match='lidar_topic'):
        core.OdometryDriver({'imu_topic': '/imu', 'base_frame': 'b'}, 10)


def _write_moving_log(path: Path, imu_topic: str | None = None) -> np.ndarray:
    """A sensor that swings and moves through the room, seen by a 10 Hz scan: its poses at the scans' ends."""
    from scipy.spatial.transform import Rotation

    def pose(t: np.ndarray) -> tuple[Rotation, np.ndarray]:
        # The yaw rate changes sign within 0.6 s, as with a handheld sensor.
        angles = np.stack([0.05 * np.sin(4 * t), 0.04 * np.sin(5 * t), 0.35 * np.sin(5 * t)], axis=-1)
        place = np.stack([0.9 * np.sin(0.9 * t), 0.6 * np.sin(1.3 * t), 0.05 * np.sin(6 * t)], axis=-1)
        return Rotation.from_euler('xyz', angles), place

    rng = np.random.default_rng(3)
    pf = M['sensor_msgs/msg/PointField']
    fields = [pf(name=n, offset=4 * i, datatype=7, count=1) for i, n in enumerate(('x', 'y', 'z', 't'))]
    start = 1_700_000_000 * 10**9
    ends = []
    with Writer(path, version=8, storage_plugin=StoragePlugin.MCAP) as writer:
        lidar = writer.add_connection('/points', 'sensor_msgs/msg/PointCloud2', typestore=TS)
        if imu_topic is not None:
            writer.add_connection(imu_topic, 'sensor_msgs/msg/Imu', typestore=TS)
        for k in range(80):
            world = _room_points(rng)[:6000]
            t = np.sort(rng.uniform(0.0, 0.1, len(world)))
            t[-1] = 0.1
            turn, place = pose(0.1 * k + t)
            rec = np.zeros((len(world), 4), dtype='<f4')
            rec[:, :3] = turn.inv().apply(world - place) + rng.normal(0.0, 0.005, world.shape)
            rec[:, 3] = t
            stamp = start + k * 100_000_000
            header = M['std_msgs/msg/Header'](
                stamp=M['builtin_interfaces/msg/Time'](sec=stamp // 10**9, nanosec=stamp % 10**9),
                frame_id='lidar')
            msg = M['sensor_msgs/msg/PointCloud2'](
                header=header, height=1, width=len(rec), fields=fields, is_bigendian=False,
                point_step=16, row_step=16 * len(rec),
                data=np.frombuffer(rec.tobytes(), np.uint8), is_dense=True)
            writer.write(lidar, stamp + 100_000_000, TS.serialize_cdr(msg, 'sensor_msgs/msg/PointCloud2'))
            turn, place = pose(np.array(0.1 * k + 0.1))
            ends.append(np.r_[place, turn.as_quat()])
    return np.array(ends)


def test_a_log_without_an_imu_is_registered_from_the_scans(tmp_path: Path, capsys) -> None:
    from lidarslam.odometry import drive
    from scipy.spatial.transform import Rotation

    truth = _write_moving_log(tmp_path / 'log')
    params = {'lidar_topic': '/points', 'imu_topic': '/imu', 'base_frame': 'lidar', 'voxel_size': 0.25,
              'lidar_timestamps.force_relative': True}
    results = [run(tmp_path / 'log', dict(params), tmp_path / name) for name in ('a', 'b')]
    assert results[0]['lidar_only'] and results[0]['imu_messages'] == 0
    assert 'has no IMU' in capsys.readouterr().err
    poses = np.loadtxt(results[0]['tum'])
    assert len(poses) == len(truth)
    # The first scan cannot be deskewed, so the odometry frame is a little off: compare in the best
    # common frame. Here the sensor turns 10 degrees during it, and the headings need two more scans.
    a, b = poses[:, 1:4], truth[:, :3]
    fit, _ = Rotation.align_vectors(b - b.mean(0), a - a.mean(0))
    assert np.linalg.norm(fit.apply(a - a.mean(0)) - (b - b.mean(0)), axis=1).max() < 0.06
    turned = (fit * Rotation.from_quat(poses[2:, 4:8])).inv() * Rotation.from_quat(truth[2:, 3:])
    assert np.degrees((turned * turned.mean().inv()).magnitude()).max() < 1.0
    covariances = []
    drive(tmp_path / 'log', dict(params), lambda out, _: covariances.append(out['pose_covariance']))
    sigmas = np.sqrt([np.diag(np.reshape(c, (6, 6))) for c in covariances[1:]])
    assert np.all((sigmas > 0.5) & (sigmas < 5.0))  # unscaled, and not the value for "not known"
    # The threads do not change it.
    assert Path(results[0]['tum']).read_bytes() == Path(results[1]['tum']).read_bytes()


def test_an_imu_under_another_name_is_not_ignored(tmp_path: Path) -> None:
    _write_moving_log(tmp_path / 'log', imu_topic='/other/imu')
    params = {'lidar_topic': '/points', 'imu_topic': '/imu', 'base_frame': 'lidar',
              'lidar_timestamps.force_relative': True}
    with pytest.raises(KeyError, match='/other/imu'):
        run(tmp_path / 'log', dict(params), tmp_path / 'out')
    assert run(tmp_path / 'log', {**params, 'lidar_only': True}, tmp_path / 'out')['lidar_only']


def test_lidar_only_takes_no_imu() -> None:
    from lidarslam.odometry import make_driver

    driver = make_driver({'lidar_topic': '/points', 'base_frame': 'lidar', 'lidar_only': True,
                          'initialization_phase': True, 'gravity_window_alignment': True})
    assert driver.lidar_only
    with pytest.raises(RuntimeError, match='lidar_only'):
        driver.add_imu(core.ImuSample())
