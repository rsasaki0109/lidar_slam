"""imu_smoothing without ROS 2: a tilting odometry and its IMU through the backend (CI smoke test)."""

from __future__ import annotations

import math
from pathlib import Path

import numpy as np
import pytest

lidarslam = pytest.importorskip('lidarslam')
core = pytest.importorskip('lidarslam._core')
if not hasattr(core, 'BackendPipeline') or not hasattr(core.BackendPipeline, 'add_imu'):
    pytest.skip('lidarslam built without the backend', allow_module_level=True)

from lidarslam import backend, live, mapping  # noqa: E402
from lidarslam.io import SensorLog  # noqa: E402
from lidarslam.mapping import BackendInputWriter  # noqa: E402

START = 1_700_000_000 * 10**9
SECONDS, SPEED = 40, 1.0
TILT = math.radians(3.0)  # the odometry's pitch error at the end
PARAMS = {'registration_method': 'SMALL_GICP', 'ndt_num_threads': 1, 'voxel_leaf_size': 0.5,
          'submap_distance_threshold': 1.0, 'distance_loop_closure': 1000.0}


def _stamp(header: core.Header, time_ns: int, frame: str) -> None:
    header.stamp.sec, header.stamp.nanosec = divmod(time_ns, 10**9)
    header.frame_id = frame


def _write_input(path: Path, with_imu: bool = True) -> None:
    """A straight level drive that the odometry bends downwards, and a level IMU at 100 Hz."""
    points = np.random.default_rng(3).uniform(-5.0, 5.0, (400, 3)).astype(np.float32)
    data = np.hstack([points, np.zeros((400, 1), dtype=np.float32)])
    out = BackendInputWriter(path)
    try:
        x = z = 0.0
        for i in range(-2, SECONDS * 100 + 3):
            t = START + i * 10_000_000
            if with_imu:
                imu = core.ImuSample()
                _stamp(imu.header, t, 'imu')
                imu.linear_acceleration = [0.0, 0.0, 9.81]
                out.write_imu('/imu', imu, t)
            if i % 10 or not 0 <= i <= SECONDS * 100:
                continue
            pitch = TILT * i / (SECONDS * 100)
            if i:
                x += 0.1 * SPEED * math.cos(pitch)
                z -= 0.1 * SPEED * math.sin(pitch)
            cloud, odom = core.PackedCloud(), core.Odometry()
            _stamp(cloud.header, t, 'base')
            _stamp(odom.header, t, 'odom')
            odom.child_frame_id = 'base'
            odom.position = [x, 0.0, z]
            odom.orientation = [0.0, math.sin(pitch / 2), 0.0, math.cos(pitch / 2)]
            cloud.height, cloud.width, cloud.point_step, cloud.is_dense = 1, 400, 16, True
            cloud.row_step = 400 * 16
            fields = []
            for k, name in enumerate(('x', 'y', 'z', 'intensity')):
                field = core.PointField()
                field.name, field.offset, field.datatype, field.count = name, 4 * k, 7, 1
                fields.append(field)
            cloud.fields = fields
            cloud.data = data.tobytes()
            out.write(cloud, odom, t)
    finally:
        out.close()


def _run(log: Path, out: Path, **params: object) -> tuple[dict, np.ndarray, str]:
    messages: list[str] = []
    summary = backend.run(log, {**PARAMS, **params}, out, log=lambda _, msg: messages.append(msg))
    return summary, np.loadtxt(out / 'trajectory_optimized.tum'), '\n'.join(messages)


def test_smoothing_levels_the_pose_graph(tmp_path: Path) -> None:
    log = tmp_path / 'input'
    _write_input(log)
    summary, plain, text = _run(log, tmp_path / 'off')
    assert summary['imu_messages'] == 0 and 'IMU smoothing' not in text
    assert plain[-1, 3] < -0.8  # the bend of the odometry

    summary, smoothed, text = _run(log, tmp_path / 'on', imu_smoothing=True)
    assert summary['imu_messages'] == SECONDS * 100 + 5
    assert 'IMU smoothing: ' in text and 'not used' not in text
    assert abs(smoothed[-1, 3]) < 0.25 * abs(plain[-1, 3])
    driven = SPEED * (smoothed[-1, 0] - START * 1e-9)
    assert smoothed[-1, 1] == pytest.approx(driven, abs=0.02)
    # What the odometry said is still written as it was.
    raw = [(tmp_path / name / 'trajectory_raw.tum').read_bytes() for name in ('off', 'on')]
    assert raw[0] == raw[1]


def test_smoothing_needs_the_imu(tmp_path: Path) -> None:
    log = tmp_path / 'input'
    _write_input(log, with_imu=False)
    with pytest.raises(KeyError, match='offline_imu_topic'):
        backend.run(log, {**PARAMS, 'imu_smoothing': True}, tmp_path / 'out')
    # The health gate goes on without the gyro.
    summary, _, _ = _run(log, tmp_path / 'gate', odometry_health_gate_enable=True,
                         odometry_health_gate_use_imu=True)
    assert summary['imu_messages'] == 0
    for wrong in ({'imu_smoothing_gyro_noise': 0.0},
                  {'extrinsic_imu2base_quat_xyzw_xyz': [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]}):
        with pytest.raises(RuntimeError, match='configured'):
            backend.run(log, {**PARAMS, 'imu_smoothing': True, **wrong}, tmp_path / 'out')


def test_map_live_and_the_recorded_input_agree(tmp_path: Path) -> None:
    if not hasattr(core, 'OdometryDriver'):
        pytest.skip('lidarslam built without the frontend')
    from test_python_mapping import ODOMETRY_PARAMS
    from test_python_odometry import _write_log
    log = tmp_path / 'log'
    _write_log(log)
    params = {'registration_method': 'SMALL_GICP', 'ndt_num_threads': 1,
              'submap_distance_threshold': 0.0, 'causal_trajectory_output': True,
              'imu_smoothing': True}
    messages: list[str] = []
    mapping.run(log, ODOMETRY_PARAMS, params, tmp_path / 'map',
                log=lambda _, msg: messages.append(msg), backend_input=tmp_path / 'input')
    assert any('IMU smoothing: ' in msg for msg in messages)
    backend.run(tmp_path / 'input', params, tmp_path / 'backend')
    session = live.Session(ODOMETRY_PARAMS, params, tmp_path / 'live')
    with SensorLog(log) as sensor_log:
        for record in sensor_log.records([session.lidar_topic, session.imu_topic]):
            add = session.add_imu if record.topic == session.imu_topic else session.add_lidar
            add(record.message)
    session.finish()
    expected = (tmp_path / 'map' / 'trajectory_optimized.tum').read_bytes()
    for name in ('backend', 'live'):
        assert (tmp_path / name / 'trajectory_optimized.tum').read_bytes() == expected, name
