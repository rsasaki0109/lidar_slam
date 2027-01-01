"""lidarslam map without ROS 2: odometry and backend in one pass (CI smoke test).

Uses the static box-room log of test_python_odometry. The odometry part must give the same
trajectory as ``lidarslam odometry`` alone, and every registered scan must reach the backend.
Byte identity with the ROS 2 path (offline node, recorded backend input, offline runner) is
checked on a real log (docs/roadmap/ros-free-core-2026-11.md), not here.
"""

from __future__ import annotations

from pathlib import Path

import pytest

lidarslam = pytest.importorskip('lidarslam')
core = pytest.importorskip('lidarslam._core')
if not (hasattr(core, 'OdometryDriver') and hasattr(core, 'BackendPipeline')):
    pytest.skip('lidarslam built without the frontend or the backend', allow_module_level=True)

from lidarslam import live, mapping, odometry  # noqa: E402
from test_python_odometry import _write_log, M, TS  # noqa: E402

ODOMETRY_PARAMS = {
    'imu_topic': '/imu', 'lidar_topic': '/points', 'base_frame': 'base_link',
    'extrinsic_imu2base_quat_xyzw_xyz': [0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0],
    'extrinsic_lidar2base_quat_xyzw_xyz': [0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0],
    'voxel_size': 0.25, 'lidar_timestamps.force_relative': True,
}


def test_one_pass_map(tmp_path: Path) -> None:
    log = tmp_path / 'log'
    _write_log(log)
    alone = odometry.run(log, ODOMETRY_PARAMS, tmp_path / 'odometry')

    messages: list[tuple[str, str]] = []
    summary = mapping.run(
        log, ODOMETRY_PARAMS,
        {'registration_method': 'SMALL_GICP', 'ndt_num_threads': 1,
         'submap_distance_threshold': 0.0},
        tmp_path / 'map', log=lambda level, msg: messages.append((level, msg)))
    out = tmp_path / 'map'
    assert summary['frames'] == alone['poses'] > 0
    assert (out / 'odometry_tum.txt').read_bytes() == Path(alone['tum']).read_bytes()
    assert any(f'Offline run complete: {summary["frames"]} pairs' in msg for _, msg in messages)
    for name in ('trajectory_raw.tum', 'trajectory_optimized.tum', 'loop_edges.csv', 'map.pcd',
                 'map_projector_info.yaml', 'map_bundle.yaml', 'pose_graph.g2o',
                 'pointcloud_map/pointcloud_map_metadata.yaml'):
        assert (out / name).is_file(), name
    assert (out / 'map_projector_info.yaml').read_text() == 'projector_type: Local\n'
    # The run report of ``lidarslam odometry``, for the map as well.
    assert Path(summary['run_report']).read_bytes() == Path(alone['run_report']).read_bytes()
    assert summary['setup_suspect'] is False


def test_one_pass_map_takes_the_barometer(tmp_path: Path) -> None:
    from lidarslam import backend
    from lidarslam.io import SensorLog
    from rosbags.rosbag2 import Reader, StoragePlugin, Writer

    msgtype = 'sensor_msgs/msg/FluidPressure'
    plain, log = tmp_path / 'plain', tmp_path / 'log'
    _write_log(plain)
    # The same log with a pressure sample beside every other IMU message (100 Hz).
    with Reader(plain) as reader, Writer(log, version=8, storage_plugin=StoragePlugin.MCAP) as writer:
        copies = {c.id: writer.add_connection(c.topic, c.msgtype, typestore=TS)
                  for c in reader.connections}
        baro = writer.add_connection('/baro', msgtype, typestore=TS)
        samples = 0
        for k, (connection, stamp, raw) in enumerate(reader.messages()):
            writer.write(copies[connection.id], stamp, raw)
            if k % 2 == 0:
                sec, nsec = divmod(stamp, 10**9)
                msg = M[msgtype](
                    header=M['std_msgs/msg/Header'](
                        stamp=M['builtin_interfaces/msg/Time'](sec=sec, nanosec=nsec),
                        frame_id='baro'),
                    fluid_pressure=101325.0, variance=0.0)
                writer.write(baro, stamp, TS.serialize_cdr(msg, msgtype))
                samples += 1

    params = {'registration_method': 'SMALL_GICP', 'ndt_num_threads': 1,
              'submap_distance_threshold': 0.0, 'save_floor_maps': True, 'barometer_topic': '/baro'}
    messages: list[str] = []
    summary = mapping.run(
        log, ODOMETRY_PARAMS, params, tmp_path / 'map',
        log=lambda level, msg: messages.append(msg), backend_input=tmp_path / 'backend_input')
    assert summary['barometer_messages'] == samples
    assert any('from barometric heights' in msg for msg in messages)

    # The recorded backend input keeps the pressures: its replay gives the same floors.
    with SensorLog(tmp_path / 'backend_input') as sensor_log:
        assert {t.name: t.count for t in sensor_log.topics()}['/baro'] == samples
    backend.run(tmp_path / 'backend_input', dict(
        params, offline_map_bundle=True,
        extrinsic_lidar2base_quat_xyzw_xyz=ODOMETRY_PARAMS['extrinsic_lidar2base_quat_xyzw_xyz']),
        tmp_path / 'replay', log=lambda level, msg: None)
    for name in ('floors.yaml', 'trajectory_optimized.tum'):
        assert (tmp_path / 'replay' / name).read_bytes() == (tmp_path / 'map' / name).read_bytes()

    # The live replay takes them too.
    live.replay(log, ODOMETRY_PARAMS, params, tmp_path / 'live', log=lambda level, msg: None)
    assert (tmp_path / 'live' / 'floors.yaml').read_bytes() == (
        tmp_path / 'map' / 'floors.yaml').read_bytes()

    with pytest.raises(KeyError, match='barometer_topic /none'):
        mapping.run(log, ODOMETRY_PARAMS, dict(params, barometer_topic='/none'), tmp_path / 'none',
                    log=lambda level, msg: None)


def test_extrinsics_of_the_log_reach_the_backend(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    """An Ouster log's own calibration places the scans in the map as the same values in the parameters do."""
    log = tmp_path / 'log'
    _write_log(log)
    lidar = [0.0, 0.0, 0.0, 1.0, 0.2, -0.1, 0.3]
    given = {**ODOMETRY_PARAMS, 'extrinsic_lidar2base_quat_xyzw_xyz': lidar}
    bare = {k: v for k, v in ODOMETRY_PARAMS.items() if not k.startswith('extrinsic_')}
    found = {'lidar': lidar, 'imu': ODOMETRY_PARAMS['extrinsic_imu2base_quat_xyzw_xyz'], 'base': 'base_link'}
    monkeypatch.setattr(odometry.ouster, 'extrinsics_from_log', lambda *_: found)
    backend_params = {'registration_method': 'SMALL_GICP', 'ndt_num_threads': 1, 'submap_distance_threshold': 0.0}
    for name, params in (('given', given), ('found', bare)):
        mapping.run(log, params, backend_params, tmp_path / name)
    assert (tmp_path / 'given' / 'map.pcd').read_bytes() == (tmp_path / 'found' / 'map.pcd').read_bytes()
