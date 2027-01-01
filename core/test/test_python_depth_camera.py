"""Depth images as LiDAR scans, without ROS 2: the conversion, and a map of a walk past boxes."""

from __future__ import annotations

from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

lidarslam = pytest.importorskip('lidarslam')
core = pytest.importorskip('lidarslam._core')

from lidarslam import depth_camera, odometry  # noqa: E402
from lidarslam.depth_camera import CAMERA_INFO, DepthCamera, IMAGE  # noqa: E402
from lidarslam.io import SensorLog  # noqa: E402
from rosbags.rosbag2 import StoragePlugin, Writer  # noqa: E402
from rosbags.typesys import get_typestore, Stores  # noqa: E402
from scipy.spatial.transform import Rotation  # noqa: E402

TS = get_typestore(Stores.ROS2_JAZZY)
M = TS.types
WIDTH, HEIGHT, FOCAL = 160, 120, 110.0
RAYS = np.stack([*np.meshgrid((np.arange(WIDTH) - 79.5) / FOCAL, (np.arange(HEIGHT) - 59.5) / FOCAL),
                 np.ones((HEIGHT, WIDTH))], axis=-1)
START = 1_700_000_000 * 10**9
SECONDS = 6.0


def _info(model: str = 'plumb_bob', d: tuple[float, ...] = (0.0,) * 5, width: int = WIDTH, height: int = HEIGHT):
    return SimpleNamespace(width=width, height=height, distortion_model=model, d=np.array(d),
                           k=np.array([FOCAL, 0, 79.5, 0, FOCAL, 59.5, 0, 0, 1.0]))


def _image(depth: np.ndarray, encoding: str, padding: int = 0, big: bool = False):
    raw = depth.astype(('>' if big else '<') + {'16UC1': 'u2', '32FC1': 'f4'}[encoding])
    rows = raw.view(np.uint8).reshape(depth.shape[0], -1)
    rows = np.hstack([rows, np.full((len(rows), padding), 255, dtype=np.uint8)])
    header = SimpleNamespace(stamp=SimpleNamespace(sec=3, nanosec=7), frame_id='depth_optical')
    return SimpleNamespace(header=header, height=depth.shape[0], width=depth.shape[1], encoding=encoding,
                           is_bigendian=int(big), step=rows.shape[1], data=rows.reshape(-1).copy())


@pytest.mark.parametrize('encoding, unit, padding, big', [
    ('16UC1', 1000.0, 0, False), ('16UC1', 1000.0, 6, True), ('32FC1', 1.0, 4, False)])
def test_pixels_become_points(encoding: str, unit: float, padding: int, big: bool) -> None:
    depth = np.full((HEIGHT, WIDTH), 2.0)
    depth[:, :10] = 0.0  # no measurement
    camera = DepthCamera(_info())
    points = camera.points(_image(depth * unit, encoding, padding, big))
    assert points.shape == (HEIGHT * (WIDTH - 10), 3)
    np.testing.assert_allclose(points, (2.0 * RAYS[:, 10:]).reshape(-1, 3), atol=1e-5)
    cloud = camera.cloud(_image(depth * unit, encoding, padding, big))
    assert (cloud.header.stamp.sec, cloud.header.stamp.nanosec, cloud.header.frame_id) == (3, 7, 'depth_optical')
    np.testing.assert_allclose(cloud.field('z'), 2.0, atol=1e-5)
    assert odometry.scan_without_times(cloud)


def test_what_is_left_out() -> None:
    depth = np.full((HEIGHT, WIDTH), 2.0)
    depth[:, 80:] = 3.0
    depth[5, 5] = np.nan
    image = _image(depth, '32FC1')
    assert len(DepthCamera(_info(), {'max_edge': 0.0}).points(image)) == HEIGHT * WIDTH - 1
    # The two columns at the step from 2 to 3 m.
    assert len(DepthCamera(_info()).points(image)) == HEIGHT * (WIDTH - 2) - 1
    assert DepthCamera(_info(), {'max_depth': 2.5}).points(image)[:, 2].max() == 2.0
    assert len(DepthCamera(_info(), {'stride': 4, 'max_edge': 0.0}).points(image)) == HEIGHT * WIDTH // 16
    assert DepthCamera(_info(), {'depth_scale': 0.5, 'max_edge': 0.0}).points(image)[:, 2].max() == 1.5


@pytest.mark.parametrize('model, d', [
    ('plumb_bob', (-0.2, 0.05, 0.001, -0.002, 0.0)),
    ('rational_polynomial', (0.5, -2.6, 0.0007, -0.0002, 1.5, 0.4, -2.4, 1.4)),
    ('equidistant', (0.05, -0.01, 0.002, 0.0))])
def test_lens_distortion(model: str, d: tuple[float, ...]) -> None:
    x, y = np.meshgrid(np.linspace(-0.5, 0.5, 21), np.linspace(-0.4, 0.4, 17))
    if model == 'equidistant':
        r = np.hypot(x, y)
        t = np.arctan(r)
        scale = t * (1 + d[0] * t**2 + d[1] * t**4 + d[2] * t**6 + d[3] * t**8) / np.maximum(r, 1e-12)
        u, v = x * scale, y * scale
    else:
        k1, k2, p1, p2, k3, k4, k5, k6 = (*d, *(0.0,) * 8)[:8]
        r2 = x * x + y * y
        radial = (1 + k1 * r2 + k2 * r2**2 + k3 * r2**3) / (1 + k4 * r2 + k5 * r2**2 + k6 * r2**3)
        u = x * radial + 2 * p1 * x * y + p2 * (r2 + 2 * x * x)
        v = y * radial + p1 * (r2 + 2 * y * y) + 2 * p2 * x * y
    got = depth_camera._undistort(u, v, model, list(d))
    np.testing.assert_allclose(got[0], x, atol=1e-5)
    np.testing.assert_allclose(got[1], y, atol=1e-5)


def test_what_is_refused() -> None:
    with pytest.raises(ValueError, match='not a depth image'):
        DepthCamera(_info()).points(SimpleNamespace(encoding='rgb8'))
    with pytest.raises(ValueError, match='its CameraInfo'):
        DepthCamera(_info(width=320)).points(_image(np.ones((HEIGHT, WIDTH)), '32FC1'))
    with pytest.raises(ValueError, match='distortion model'):
        DepthCamera(_info('strange', (0.1,)))
    with pytest.raises(ValueError, match='not calibrated'):
        DepthCamera(SimpleNamespace(**{**vars(_info()), 'k': np.zeros(9)}))
    with pytest.raises(KeyError, match='depth_camera.strid'):
        depth_camera.split_parameters({'depth_camera.strid': 2})


def _walk(t: float) -> np.ndarray:
    """The camera's position in the room (camera axes: x right, y down, z forward), from rest."""
    s = np.clip(t - 1.0, 0.0, None)
    return np.array([0.25 * (1 - np.cos(s)), 0.05 * np.sin(s) ** 2, 0.1 * s * s / (1 + 0.3 * s)])


def _yaw(t: float) -> float:
    return 0.4 * (1 - np.cos(max(t - 1.0, 0.0)))


def _axes(t: float) -> np.ndarray:
    """Camera to room: turned about y, which points down."""
    return Rotation.from_euler('y', _yaw(t)).as_matrix()


def _depth(position: np.ndarray, axes: np.ndarray) -> np.ndarray:
    """What the camera sees of a 6 x 3 x 10 m room with three boxes."""
    boxes = [((-3.0, -1.5, -2.0), (3.0, 1.5, 8.0)), ((-2.0, 0.3, 3.0), (-1.0, 1.5, 4.0)),
             ((0.8, -0.4, 4.5), (1.8, 1.5, 5.5)), ((-0.6, 0.6, 6.0), (0.3, 1.5, 7.0))]
    rays = RAYS @ axes.T
    with np.errstate(divide='ignore', invalid='ignore'):
        planes = [np.stack([(np.array(low) - position) / rays, (np.array(high) - position) / rays])
                  for low, high in boxes]
    depth = np.maximum(*planes[0]).min(axis=-1)
    for low_high in planes[1:]:
        enter, leave = np.minimum(*low_high).max(axis=-1), np.maximum(*low_high).min(axis=-1)
        depth = np.where((enter < leave) & (enter > 0), np.minimum(depth, enter), depth)
    return depth


def _write_log(path: Path, with_info: bool = True, times: bool = True) -> None:
    random = np.random.default_rng(1)

    def header(ns: int, frame: str):
        return M['std_msgs/msg/Header'](
            stamp=M['builtin_interfaces/msg/Time'](sec=ns // 10**9, nanosec=ns % 10**9), frame_id=frame)

    with Writer(path, version=8, storage_plugin=StoragePlugin.MCAP) as writer:
        image = writer.add_connection('/cam/depth/image_rect_raw', IMAGE, typestore=TS)
        info = writer.add_connection('/cam/depth/camera_info', CAMERA_INFO, typestore=TS)
        imu = writer.add_connection('/cam/imu', 'sensor_msgs/msg/Imu', typestore=TS)
        vec, zero = M['geometry_msgs/msg/Vector3'], np.zeros(9)
        roi = M['sensor_msgs/msg/RegionOfInterest'](
            x_offset=0, y_offset=0, height=0, width=0, do_rectify=False)
        for i in range(int(SECONDS * 200) + 5):
            t, ns = i / 200.0, START + i * 5_000_000
            h = 1e-3
            a = (_walk(t + h) - 2 * _walk(t) + _walk(t - h)) / h**2
            a -= [0.0, 9.81, 0.0]  # y is down
            a = a @ _axes(t)
            rate = (_yaw(t + h) - _yaw(t - h)) / (2 * h)
            msg = M['sensor_msgs/msg/Imu'](
                header=header(ns, 'imu'),
                orientation=M['geometry_msgs/msg/Quaternion'](x=0.0, y=0.0, z=0.0, w=1.0),
                orientation_covariance=zero, angular_velocity=vec(x=0.0, y=float(rate), z=0.0),
                angular_velocity_covariance=zero, linear_acceleration=vec(*map(float, a)),
                linear_acceleration_covariance=zero)
            writer.write(imu, ns, TS.serialize_cdr(msg, msg.__msgtype__))
            if i % 10:
                continue
            if with_info:
                msg = M[CAMERA_INFO](
                    header=header(ns, 'cam'), height=HEIGHT, width=WIDTH, distortion_model='plumb_bob',
                    d=np.zeros(5), k=_info().k, r=np.eye(3).reshape(-1), p=np.zeros(12), binning_x=0,
                    binning_y=0, roi=roi)
                writer.write(info, ns, TS.serialize_cdr(msg, msg.__msgtype__))
            depth = _depth(_walk(t), _axes(t)) + random.normal(0.0, 0.003, (HEIGHT, WIDTH))
            depth = np.round(depth * 1000).astype('<u2')
            msg = M[IMAGE](header=header(ns, 'cam'), height=HEIGHT, width=WIDTH, encoding='16UC1',
                           is_bigendian=0, step=2 * WIDTH, data=depth.view(np.uint8).reshape(-1))
            writer.write(image, ns, TS.serialize_cdr(msg, msg.__msgtype__))


ODOMETRY_PARAMS = {
    'imu_topic': '/cam/imu', 'lidar_topic': '/cam/depth/image_rect_raw', 'base_frame': 'cam',
    'extrinsic_imu2base_quat_xyzw_xyz': [0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0],
    'extrinsic_lidar2base_quat_xyzw_xyz': [0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0],
    'voxel_size': 0.1, 'min_range': 0.2, 'depth_camera.max_depth': 8.0,
}


def _check(tum: Path, level: bool = True) -> None:
    """The trajectory is the walk, within 2 cm and 0.5 deg, in a frame with z up."""
    rows = np.loadtxt(tum)
    times = rows[:, 0] - START * 1e-9
    turns = Rotation.from_quat(rows[:, 4:8])
    np.testing.assert_allclose((turns[0].inv().apply(rows[:, 1:4] - rows[0, 1:4])),
                               [_walk(t) - _walk(0) for t in times], atol=0.02)
    truth = Rotation.from_matrix([_axes(t) for t in times])
    assert np.degrees((truth.inv() * turns[0].inv() * turns).magnitude().max()) < 0.5
    if level:
        np.testing.assert_allclose(turns[0].apply([0.0, -1.0, 0.0]), [0.0, 0.0, 1.0], atol=0.01)


@pytest.mark.parametrize('lidar_only', [False, True])
def test_odometry_on_depth_images(tmp_path: Path, capsys: pytest.CaptureFixture, lidar_only: bool) -> None:
    if not hasattr(core, 'OdometryDriver'):
        pytest.skip('lidarslam built without the frontend')
    log = tmp_path / 'log'
    _write_log(log)
    summary = odometry.run(log, {**ODOMETRY_PARAMS, 'lidar_only': lidar_only}, tmp_path / 'odometry')
    assert 'deskew: false' in capsys.readouterr().err
    assert summary['lidar_only'] == lidar_only
    assert summary['poses'] >= SECONDS * 20 - 3
    _check(Path(summary['tum']), level=not lidar_only)


def test_plane_odometry_waits_for_the_imu(tmp_path: Path) -> None:
    """A scan is registered once a newer IMU sample is there; samples of the past change nothing."""
    if not hasattr(core, 'OdometryDriver'):
        pytest.skip('lidarslam built without the frontend')
    log = tmp_path / 'log'
    _write_log(log)
    params = {k: v for k, v in ODOMETRY_PARAMS.items() if not k.startswith('depth_camera.')}
    driver = core.OdometryDriver({**params, 'plane_odometry': True, 'deskew': False}, 10)
    assert not driver.lidar_only
    with SensorLog(log, depth=('/cam/depth/image_rect_raw', {})) as records:
        messages = [(r.topic, r.message) for r in records.records()]
    imu = [m for topic, m in messages if topic == '/cam/imu']
    scans = [m for topic, m in messages if topic != '/cam/imu'][:3]
    for scan in scans:
        driver.add_lidar(scan)
    for sample in imu[:20]:
        driver.add_imu(sample)
    assert driver.pending_lidar_frames == 3 and not driver.take_outputs()
    for sample in imu[:100]:
        driver.add_imu(sample)
    assert driver.pending_lidar_frames == 0
    assert [o['time_ns'] for o in driver.take_outputs()] == [START + i * 50_000_000 for i in range(3)]

    # An IMU that starts after the first two scans: the third one is the first registered.
    driver = core.OdometryDriver({**params, 'plane_odometry': True, 'deskew': False}, 10)
    for scan in scans:
        driver.add_lidar(scan)
    for sample in imu[15:120]:
        driver.add_imu(sample)
    assert [o['time_ns'] for o in driver.take_outputs()] == [START + 100_000_000]


def test_map_and_live_on_depth_images(tmp_path: Path) -> None:
    if not (hasattr(core, 'OdometryDriver') and hasattr(core, 'BackendPipeline')):
        pytest.skip('lidarslam built without the frontend or the backend')
    from lidarslam import live, mapping
    log = tmp_path / 'log'
    _write_log(log)
    backend_params = {'registration_method': 'SMALL_GICP', 'ndt_num_threads': 1, 'voxel_leaf_size': 0.1,
                      'submap_distance_threshold': 0.2, 'causal_trajectory_output': True}
    mapping.run(log, ODOMETRY_PARAMS, backend_params, tmp_path / 'map')
    live.replay(log, ODOMETRY_PARAMS, backend_params, tmp_path / 'live')
    _check(tmp_path / 'map' / 'odometry_tum.txt')
    for name in ('odometry_tum.txt', 'map.pcd'):
        assert (tmp_path / 'map' / name).read_bytes() == (tmp_path / 'live' / name).read_bytes(), name


def test_depth_images_need_their_camera_info(tmp_path: Path) -> None:
    log = tmp_path / 'log'
    _write_log(log, with_info=False)
    with pytest.raises(KeyError, match='camera_info_topic'):
        with SensorLog(log, depth=('/cam/depth/image_rect_raw', {})):
            pass
    # Without being named as the depth topic, an image is no scan.
    with SensorLog(log) as plain:
        assert {r.topic for r in plain.records()} == {'/cam/imu'}


def test_check_setup_reads_depth_images(tmp_path: Path) -> None:
    from lidarslam import setup_check
    log = tmp_path / 'log'
    _write_log(log)
    result, found = setup_check.run(log, params=ODOMETRY_PARAMS)
    assert not [f for f in found if f['code'].startswith('POINT_TIME')]
    assert result['lidar_topic'] == '/cam/depth/image_rect_raw'
    assert result['accel_unit'] == 'm/s^2' and result['scans'] > 100
    with pytest.raises(ValueError, match='no LiDAR topic'):
        setup_check.run(log)
