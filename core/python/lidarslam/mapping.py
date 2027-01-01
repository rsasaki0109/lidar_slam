"""Frontend and backend in one pass over a sensor log, without ROS 2.

RKO-LIO (:mod:`lidarslam.odometry`) registers each LiDAR scan; its deskewed scan and odometry go,
in memory, to the graph_based_slam offline backend (:mod:`lidarslam.backend`) as the messages the
ROS 2 offline node publishes on ``/rko_lio/frame`` and ``/rko_lio/odometry``: the same fields,
frames and stamps, so the backend sees what it would read from a recorded backend input. With
the backend's ``use_gnss``, the log's NavSatFix messages of ``gnss_topic`` go to the backend as
they are read, as the ROS 2 offline node republishes them; so do the FluidPressure messages of its
``barometer_topic`` and ``barometer_reference_topic``.
"""

from __future__ import annotations

import math
from pathlib import Path
from typing import Any, Callable, Iterable

import numpy as np

from lidarslam import _core
from lidarslam.backend import barometer_handlers
from lidarslam.extension import as_extensions, Extension
from lidarslam.io import NAV_SAT_FIX, SensorLog
from lidarslam.odometry import drive, fill_extrinsics, write_run_report
from lidarslam.params import overridden_names, warn_unread_overrides

_XYZ_FIELDS = [('x', 0), ('y', 4), ('z', 8)]
_FLOAT32 = 7


def _header(time_ns: int, frame_id: str) -> _core.Header:
    header = _core.Header()
    header.stamp.sec, header.stamp.nanosec = divmod(int(time_ns), 1_000_000_000)
    header.frame_id = frame_id
    return header


def deskewed_cloud(output: dict[str, Any], lidar_frame: str) -> _core.PackedCloud:
    """The offline node's /rko_lio/frame: x, y, z as float32 with 4 bytes of padding a point."""
    scan = np.asarray(output['deskewed_scan'], dtype=np.float64).reshape(-1, 3)
    packed = np.zeros((len(scan), 4), dtype='<f4')
    packed[:, :3] = scan  # double -> float rounds to nearest, as static_cast<float>
    cloud = _core.PackedCloud()
    cloud.header = _header(output['time_ns'], lidar_frame)
    cloud.height = 1
    cloud.width = len(scan)
    cloud.fields = [_core.PointField(name, offset, _FLOAT32, 1) for name, offset in _XYZ_FIELDS]
    cloud.is_bigendian = False
    cloud.point_step = 16
    cloud.row_step = 16 * len(scan)
    cloud.data = packed
    cloud.is_dense = False
    return cloud


def odometry_message(output: dict[str, Any], odom_frame: str, base_frame: str) -> _core.Odometry:
    """The offline node's /rko_lio/odometry."""
    odom = _core.Odometry()
    odom.header = _header(output['time_ns'], odom_frame)
    odom.child_frame_id = base_frame
    pose = output['pose']
    odom.position = list(pose[:3])
    odom.orientation = list(pose[3:7])
    odom.pose_covariance = list(output['pose_covariance'])
    odom.linear_velocity = list(output['velocity'])
    odom.angular_velocity = list(output['angular_velocity'])
    odom.twist_covariance = list(output['twist_covariance'])
    return odom


class BackendInputWriter:
    """Records the messages the backend reads as a rosbag2 (MCAP) backend input.

    The same topics, types and stamps as ``record_backend_input.sh`` records from the ROS 2
    offline node (log time = message stamp), so the replay and merge tools read it.
    """

    def __init__(self, path: str | Path):
        from rosbags.rosbag2 import StoragePlugin, Writer
        from rosbags.typesys import Stores, get_typestore

        self._ts = get_typestore(Stores.ROS2_JAZZY)
        self._writer = Writer(Path(path), version=8, storage_plugin=StoragePlugin.MCAP)
        self._writer.open()
        self._odom = self._writer.add_connection(
            '/rko_lio/odometry', 'nav_msgs/msg/Odometry', typestore=self._ts)
        self._frame = self._writer.add_connection(
            '/rko_lio/frame', 'sensor_msgs/msg/PointCloud2', typestore=self._ts)
        self._fix = None  # added with the first fix, so an input without GNSS has no such topic
        self._imu = None  # likewise, with a backend that takes the IMU
        self._pressure: dict[str, Any] = {}  # likewise, by barometer topic

    def _header(self, header: _core.Header) -> Any:
        m = self._ts.types
        return m['std_msgs/msg/Header'](
            stamp=m['builtin_interfaces/msg/Time'](
                sec=header.stamp.sec, nanosec=header.stamp.nanosec),
            frame_id=header.frame_id)

    def write(self, cloud: _core.PackedCloud, odom: _core.Odometry, time_ns: int) -> None:
        m = self._ts.types
        fields = [m['sensor_msgs/msg/PointField'](
            name=f.name, offset=f.offset, datatype=f.datatype, count=f.count)
            for f in cloud.fields]
        frame = m['sensor_msgs/msg/PointCloud2'](
            header=self._header(cloud.header), height=cloud.height, width=cloud.width,
            fields=fields, is_bigendian=cloud.is_bigendian, point_step=cloud.point_step,
            row_step=cloud.row_step, data=np.frombuffer(cloud.data, dtype=np.uint8),
            is_dense=cloud.is_dense)
        vec, point = m['geometry_msgs/msg/Vector3'], m['geometry_msgs/msg/Point']
        odometry = m['nav_msgs/msg/Odometry'](
            header=self._header(odom.header), child_frame_id=odom.child_frame_id,
            pose=m['geometry_msgs/msg/PoseWithCovariance'](
                pose=m['geometry_msgs/msg/Pose'](
                    position=point(x=odom.position[0], y=odom.position[1], z=odom.position[2]),
                    orientation=m['geometry_msgs/msg/Quaternion'](
                        x=odom.orientation[0], y=odom.orientation[1], z=odom.orientation[2],
                        w=odom.orientation[3])),
                covariance=np.asarray(odom.pose_covariance, dtype=np.float64)),
            twist=m['geometry_msgs/msg/TwistWithCovariance'](
                twist=m['geometry_msgs/msg/Twist'](
                    linear=vec(x=odom.linear_velocity[0], y=odom.linear_velocity[1],
                               z=odom.linear_velocity[2]),
                    angular=vec(x=odom.angular_velocity[0], y=odom.angular_velocity[1],
                                z=odom.angular_velocity[2])),
                covariance=np.asarray(odom.twist_covariance, dtype=np.float64)))
        self._writer.write(
            self._frame, time_ns, self._ts.serialize_cdr(frame, 'sensor_msgs/msg/PointCloud2'))
        self._writer.write(
            self._odom, time_ns, self._ts.serialize_cdr(odometry, 'nav_msgs/msg/Odometry'))

    def write_fix(self, topic: str, fix: _core.NavSatFix, time_ns: int) -> None:
        """A NavSatFix of the backend's gnss_topic, at its log time in the sensor log."""
        m = self._ts.types
        if self._fix is None:
            self._fix = self._writer.add_connection(
                topic, 'sensor_msgs/msg/NavSatFix', typestore=self._ts)
        msg = m['sensor_msgs/msg/NavSatFix'](
            header=self._header(fix.header),
            status=m['sensor_msgs/msg/NavSatStatus'](status=fix.status, service=fix.service),
            latitude=fix.latitude, longitude=fix.longitude, altitude=fix.altitude,
            position_covariance=np.asarray(fix.position_covariance, dtype=np.float64),
            position_covariance_type=fix.position_covariance_type)
        self._writer.write(
            self._fix, time_ns, self._ts.serialize_cdr(msg, 'sensor_msgs/msg/NavSatFix'))

    def write_imu(self, topic: str, imu: _core.ImuSample, time_ns: int) -> None:
        """An Imu of the odometry's IMU topic, under the backend's offline_imu_topic."""
        msgtype = 'sensor_msgs/msg/Imu'
        m = self._ts.types
        if self._imu is None:
            self._imu = self._writer.add_connection(topic, msgtype, typestore=self._ts)
        vec = m['geometry_msgs/msg/Vector3']

        def covariance(values: Any) -> Any:
            return np.asarray(values, dtype=np.float64)

        msg = m[msgtype](
            header=self._header(imu.header),
            orientation=m['geometry_msgs/msg/Quaternion'](*map(float, imu.orientation)),
            orientation_covariance=covariance(imu.orientation_covariance),
            angular_velocity=vec(*map(float, imu.angular_velocity)),
            angular_velocity_covariance=covariance(imu.angular_velocity_covariance),
            linear_acceleration=vec(*map(float, imu.linear_acceleration)),
            linear_acceleration_covariance=covariance(imu.linear_acceleration_covariance))
        self._writer.write(self._imu, time_ns, self._ts.serialize_cdr(msg, msgtype))

    def write_pressure(self, topic: str, pressure: _core.FluidPressure, time_ns: int) -> None:
        """A FluidPressure of a barometer topic, at its log time in the sensor log."""
        msgtype = 'sensor_msgs/msg/FluidPressure'
        if topic not in self._pressure:
            self._pressure[topic] = self._writer.add_connection(topic, msgtype, typestore=self._ts)
        msg = self._ts.types[msgtype](
            header=self._header(pressure.header), fluid_pressure=pressure.fluid_pressure,
            variance=pressure.variance)
        self._writer.write(self._pressure[topic], time_ns, self._ts.serialize_cdr(msg, msgtype))

    def close(self) -> None:
        self._writer.close()


def run(log_path: str | Path, odometry_params: dict[str, Any], backend_params: dict[str, Any],
        out_dir: str | Path, log: Callable[[str, str], None] | None = None,
        backend_input: str | Path | None = None,
        extensions: Iterable[Extension] | None = None) -> dict[str, Any]:
    """Maps a sensor log: odometry, then the backend on its deskewed scans; returns a summary.

    ``odometry_params`` are the RKO-LIO node's, ``backend_params`` the ``graph_based_slam`` ones.
    As the ROS 2 launch file does, the backend takes ``extrinsic_lidar2base_quat_xyzw_xyz`` from
    the odometry parameters. Writes the backend's files and, unless ``offline_map_bundle`` is
    false, the Autoware map bundle to ``out_dir``, and the odometry trajectory (TUM) to
    ``out_dir/odometry_tum.txt``. What may have gone wrong goes to ``out_dir/odometry_run_report.json``
    and to stderr. ``extensions``: :class:`lidarslam.extension.Extension` objects.
    """
    out = Path(out_dir)
    out.mkdir(parents=True, exist_ok=True)
    odometry_params = dict(odometry_params)
    odometry_params['publish_deskewed_scan'] = True
    overrides = overridden_names(backend_params)
    backend_params = dict(backend_params)
    fill_extrinsics(odometry_params, log_path)
    for name in ('extrinsic_lidar2base_quat_xyzw_xyz', 'extrinsic_imu2base_quat_xyzw_xyz'):
        if odometry_params.get(name) is not None:
            backend_params[name] = [float(v) for v in odometry_params[name]]
    # The Autoware map bundle (pointcloud_map/, map.pcd, map_projector_info.yaml, ...) unless the
    # caller turns it off.
    backend_params.setdefault('offline_map_bundle', True)
    backend_params['bag_path'] = str(log_path)
    backend_params['output_dir'] = str(out)

    pipeline = _core.BackendPipeline(backend_params, log)
    if not pipeline.configure():
        raise RuntimeError('the backend could not be configured (see its log)')
    warn_unread_overrides(overrides, pipeline.requested_parameters, log)
    with SensorLog(log_path) as sensor_log:
        types = {t.name: t.msgtype for t in sensor_log.topics()}
    barometer = barometer_handlers(pipeline, types)
    extensions = as_extensions(extensions)
    extensions.start('map', log_path, out, odometry_params, backend_params, log)
    extensions.attach(pipeline)
    pipeline.begin()

    base_frame = str(odometry_params.get('base_frame', ''))
    odom_frame = str(odometry_params.get('odom_frame') or 'odom')
    frames = {'count': 0}
    rows: list[list[Any]] = []
    speeds: list[float] = []
    recorder = BackendInputWriter(backend_input) if backend_input is not None else None

    def on_output(output: dict[str, Any], state: dict[str, Any]) -> None:
        lidar_frame = str(odometry_params.get('lidar_frame') or state['lidar_frame_id'] or '')
        if lidar_frame.startswith('/'):
            lidar_frame = lidar_frame[1:]
        # The node publishes the frame first, then the odometry.
        cloud = deskewed_cloud(output, lidar_frame)
        odom = odometry_message(output, odom_frame, base_frame)
        if recorder is not None:
            recorder.write(cloud, odom, output['time_ns'])
        pipeline.add_cloud(cloud)
        pipeline.add_odometry(odom)
        frames['count'] += 1
        rows.append([output['time_ns'], *output['pose']])
        speeds.append(math.hypot(*output.get('velocity', (0.0, 0.0, 0.0))))

    passthrough = {}
    gnss_fixes = {'count': 0}
    if pipeline.uses_gnss and types.get(pipeline.gnss_topic) == NAV_SAT_FIX:
        def on_fix(record: Any) -> None:
            if recorder is not None:
                recorder.write_fix(pipeline.gnss_topic, record.message, record.log_time_ns)
            pipeline.add_gnss_fix(record.message)
            gnss_fixes['count'] += 1

        passthrough[pipeline.gnss_topic] = on_fix

    def on_imu(record: Any) -> None:
        if recorder is not None:
            recorder.write_imu(pipeline.imu_topic, record.message, record.log_time_ns)
        pipeline.add_imu(record.message)

    pressures = {'count': 0}

    def on_pressure(record: Any) -> None:
        if recorder is not None:
            recorder.write_pressure(record.topic, record.message, record.log_time_ns)
        barometer[record.topic](record.message)
        pressures['count'] += record.topic == pipeline.barometer_topic

    passthrough.update({topic: on_pressure for topic in barometer})

    try:
        state = drive(log_path, odometry_params, on_output, passthrough,
                      on_imu if pipeline.uses_imu else None, extensions)
    finally:
        if recorder is not None:
            recorder.close()
    state['driver'].write_tum(str(out / 'odometry_tum.txt'))
    if not pipeline.finish():
        raise RuntimeError('the backend failed (see its log)')
    # Last, so that it is not lost among the backend's lines.
    report_path, issues, hint = write_run_report(out, 'odometry', log_path, rows, speeds, state['setup'])
    return extensions.finish({
        'output_dir': str(out),
        'frames': frames['count'],
        'lidar_only': state['driver'].lidar_only,
        'imu_messages': state['imu_messages'],
        'lidar_messages': state['lidar_messages'],
        'gnss_fixes': gnss_fixes['count'],
        'barometer_messages': pressures['count'],
        'dropped_trailing_frames': state['driver'].pending_lidar_frames,
        'run_report': str(report_path),
        'issues': len(issues),
        'setup_suspect': hint['suspect'],
    })
