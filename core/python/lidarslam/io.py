"""Read sensor logs without ROS 2.

Bags are read with `rosbags` (pure Python): rosbag2 directories (MCAP or SQLite3) and ROS 1
``.bag`` files. Messages of the types the mapping pipeline uses are converted into the
core's plain types, which mirror the ROS 2 messages field for field:

* ``sensor_msgs/msg/PointCloud2`` -> :class:`lidarslam._core.PackedCloud`
* ``sensor_msgs/msg/Imu`` -> :class:`lidarslam._core.ImuSample`
* ``sensor_msgs/msg/FluidPressure`` -> :class:`lidarslam._core.FluidPressure`
* ``sensor_msgs/msg/NavSatFix`` -> :class:`lidarslam._core.NavSatFix`
* ``nav_msgs/msg/Odometry`` -> :class:`lidarslam._core.Odometry`
* ``velodyne_msgs/msg/VelodyneScan`` -> :class:`lidarslam._core.PackedCloud`, decoded by the
  :class:`lidarslam.velodyne.Decoder` given to :class:`SensorLog` (as velodyne_transform_node)
* ``sensor_msgs/msg/Image`` -> :class:`lidarslam._core.PackedCloud`, for the depth image topic
  given to :class:`SensorLog` (:mod:`lidarslam.depth_camera`)
"""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
from typing import Any, Iterable, Iterator

from rosbags.highlevel import AnyReader
from rosbags.typesys import Stores, get_typestore

from lidarslam import _core
from lidarslam.depth_camera import CAMERA_INFO, camera_info_topic, DepthCamera, IMAGE
from lidarslam.velodyne import VELODYNE_SCAN, register_types as _register_velodyne_types

POINT_CLOUD2 = 'sensor_msgs/msg/PointCloud2'
IMU = 'sensor_msgs/msg/Imu'
NAV_SAT_FIX = 'sensor_msgs/msg/NavSatFix'
FLUID_PRESSURE = 'sensor_msgs/msg/FluidPressure'
ODOMETRY = 'nav_msgs/msg/Odometry'
# The Livox driver's own point message (xfer_format 1), read as a PointCloud2.
LIVOX_TYPES = ('livox_ros_driver2/msg/CustomMsg', 'livox_ros_driver/msg/CustomMsg')
SUPPORTED_TYPES = (
    POINT_CLOUD2, IMU, NAV_SAT_FIX, FLUID_PRESSURE, ODOMETRY, VELODYNE_SCAN, *LIVOX_TYPES)
LIDAR_TYPES = (POINT_CLOUD2, *LIVOX_TYPES)


@dataclass(frozen=True)
class TopicInfo:
    name: str
    msgtype: str
    count: int


@dataclass(frozen=True)
class Record:
    topic: str
    log_time_ns: int
    # PackedCloud (also for a decoded VelodyneScan), ImuSample, NavSatFix, FluidPressure, Odometry
    message: Any


def _header(src: Any) -> _core.Header:
    header = _core.Header()
    header.stamp.sec = int(src.stamp.sec)
    header.stamp.nanosec = int(src.stamp.nanosec)
    header.frame_id = str(src.frame_id)
    return header


def to_packed_cloud(msg: Any) -> _core.PackedCloud:
    cloud = _core.PackedCloud()
    cloud.header = _header(msg.header)
    cloud.height = int(msg.height)
    cloud.width = int(msg.width)
    cloud.fields = [
        _core.PointField(str(f.name), int(f.offset), int(f.datatype), int(f.count))
        for f in msg.fields
    ]
    cloud.is_bigendian = bool(msg.is_bigendian)
    cloud.point_step = int(msg.point_step)
    cloud.row_step = int(msg.row_step)
    cloud.data = memoryview(msg.data).cast('B')
    cloud.is_dense = bool(msg.is_dense)
    return cloud


# A Livox CustomPoint as a packed record: offset_time (uint32 ns from the header stamp, which
# RKO-LIO reads natively), x y z (float32), intensity (the reflectivity), tag, line (uint8);
# the browser app reads the same layout (docs/demo/rosbag2_reader.js decodeLivoxCustomMsg).
_LIVOX_FIELDS = (('offset_time', 0, 6), ('x', 4, 7), ('y', 8, 7), ('z', 12, 7),
                 ('intensity', 16, 2), ('tag', 17, 2), ('line', 18, 2))
_LIVOX_STEP = 20


def livox_to_packed_cloud(msg: Any) -> _core.PackedCloud:
    import numpy as np

    points = msg.points
    rec = np.zeros(len(points), dtype=np.dtype({
        'names': [name for name, _, _ in _LIVOX_FIELDS],
        'formats': ['<u4', '<f4', '<f4', '<f4', 'u1', 'u1', 'u1'],
        'offsets': [offset for _, offset, _ in _LIVOX_FIELDS], 'itemsize': _LIVOX_STEP}))
    if len(points):
        rec['offset_time'] = [p.offset_time for p in points]
        rec['x'] = [p.x for p in points]
        rec['y'] = [p.y for p in points]
        rec['z'] = [p.z for p in points]
        rec['intensity'] = [p.reflectivity for p in points]
        rec['tag'] = [p.tag for p in points]
        rec['line'] = [p.line for p in points]
    cloud = _core.PackedCloud()
    cloud.header = _header(msg.header)
    cloud.height = 1
    cloud.width = len(points)
    cloud.fields = [_core.PointField(name, offset, datatype, 1) for name, offset, datatype in _LIVOX_FIELDS]
    cloud.is_bigendian = False
    cloud.point_step = _LIVOX_STEP
    cloud.row_step = _LIVOX_STEP * len(points)
    cloud.data = memoryview(rec.tobytes()).cast('B')
    cloud.is_dense = True
    return cloud


def _register_livox_types(typestore: Any) -> None:
    """Add the Livox drivers' CustomMsg types to a typestore that lacks them.

    Needed for bags without message definitions, e.g. rosbag2 SQLite.
    """
    from rosbags.typesys import get_types_from_msg

    types: dict[str, Any] = {}
    for package in ('livox_ros_driver2', 'livox_ros_driver'):
        if f'{package}/msg/CustomMsg' in typestore.types:
            continue
        types.update(get_types_from_msg(
            'uint32 offset_time\nfloat32 x\nfloat32 y\nfloat32 z\nuint8 reflectivity\nuint8 tag\nuint8 line\n',
            f'{package}/msg/CustomPoint'))
        types.update(get_types_from_msg(
            'std_msgs/Header header\nuint64 timebase\nuint32 point_num\nuint8 lidar_id\nuint8[3] rsvd\n'
            f'{package}/CustomPoint[] points\n', f'{package}/msg/CustomMsg'))
    if types:
        typestore.register(types)


def to_imu_sample(msg: Any) -> _core.ImuSample:
    imu = _core.ImuSample()
    imu.header = _header(msg.header)
    q = msg.orientation
    imu.orientation = [float(q.x), float(q.y), float(q.z), float(q.w)]
    imu.orientation_covariance = [float(v) for v in msg.orientation_covariance]
    w = msg.angular_velocity
    imu.angular_velocity = [float(w.x), float(w.y), float(w.z)]
    imu.angular_velocity_covariance = [float(v) for v in msg.angular_velocity_covariance]
    a = msg.linear_acceleration
    imu.linear_acceleration = [float(a.x), float(a.y), float(a.z)]
    imu.linear_acceleration_covariance = [float(v) for v in msg.linear_acceleration_covariance]
    return imu


def to_nav_sat_fix(msg: Any) -> _core.NavSatFix:
    fix = _core.NavSatFix()
    fix.header = _header(msg.header)
    fix.status = int(msg.status.status)
    fix.service = int(msg.status.service)
    fix.latitude = float(msg.latitude)
    fix.longitude = float(msg.longitude)
    fix.altitude = float(msg.altitude)
    fix.position_covariance = [float(v) for v in msg.position_covariance]
    fix.position_covariance_type = int(msg.position_covariance_type)
    return fix


def to_fluid_pressure(msg: Any) -> _core.FluidPressure:
    pressure = _core.FluidPressure()
    pressure.header = _header(msg.header)
    pressure.fluid_pressure = float(msg.fluid_pressure)
    pressure.variance = float(msg.variance)
    return pressure


def to_odometry(msg: Any) -> _core.Odometry:
    odom = _core.Odometry()
    odom.header = _header(msg.header)
    odom.child_frame_id = str(msg.child_frame_id)
    p, q = msg.pose.pose.position, msg.pose.pose.orientation
    odom.position = [float(p.x), float(p.y), float(p.z)]
    odom.orientation = [float(q.x), float(q.y), float(q.z), float(q.w)]
    odom.pose_covariance = [float(v) for v in msg.pose.covariance]
    v, w = msg.twist.twist.linear, msg.twist.twist.angular
    odom.linear_velocity = [float(v.x), float(v.y), float(v.z)]
    odom.angular_velocity = [float(w.x), float(w.y), float(w.z)]
    odom.twist_covariance = [float(c) for c in msg.twist.covariance]
    return odom


_CONVERTERS = {
    POINT_CLOUD2: to_packed_cloud,
    IMU: to_imu_sample,
    NAV_SAT_FIX: to_nav_sat_fix,
    FLUID_PRESSURE: to_fluid_pressure,
    ODOMETRY: to_odometry,
    **{livox: livox_to_packed_cloud for livox in LIVOX_TYPES},
}


class SensorLog:
    """A recorded sensor log (rosbag2 directory or ROS 1 bag), opened without ROS 2."""

    def __init__(self, path: str | Path, velodyne: Any = None,
                 depth: tuple[str, dict[str, Any]] | None = None, as_read: Iterable[str] = ()):
        """``velodyne``: a :class:`lidarslam.velodyne.Decoder` for VelodyneScan topics.

        ``depth``: a depth image topic and its ``depth_camera.*`` settings. ``as_read``: topics that may
        be of any type; a type that is not supported comes as the rosbags library's message.
        """
        self.path = Path(path)
        if not self.path.exists():
            raise FileNotFoundError(self.path)
        typestore = get_typestore(Stores.LATEST)
        _register_velodyne_types(typestore)
        _register_livox_types(typestore)
        self._reader = AnyReader([self.path], default_typestore=typestore)
        self._converters = dict(_CONVERTERS)
        if velodyne is not None:
            self._converters[VELODYNE_SCAN] = velodyne.decode
        self._depth_topic, self._depth_settings = depth or (None, {})
        self._as_read = set(as_read)

    def __enter__(self) -> 'SensorLog':
        self._reader.open()
        if self._depth_topic is not None:
            try:
                self._converters[IMAGE] = self._depth_camera().cloud
            except Exception:
                self._reader.close()
                raise
        return self

    def _depth_camera(self) -> DepthCamera:
        """The depth camera of the first CameraInfo in the log."""
        topic = camera_info_topic(self._depth_topic, self._depth_settings)
        infos = [c for c in self._reader.connections if c.topic == topic and c.msgtype == CAMERA_INFO]
        for connection, _, raw in self._reader.messages(connections=infos) if infos else ():
            return DepthCamera(self._reader.deserialize(raw, connection.msgtype), self._depth_settings)
        raise KeyError(f'{topic}: no {CAMERA_INFO} for the depth images of {self._depth_topic} in {self.path} '
                       '(depth_camera.camera_info_topic)')

    def __exit__(self, *exc: object) -> None:
        self._reader.close()

    def topics(self) -> list[TopicInfo]:
        return sorted(
            (TopicInfo(name, info.msgtype or '', int(info.msgcount))
             for name, info in self._reader.topics.items()),
            key=lambda t: t.name)

    def _converts(self, connection: Any) -> bool:
        return (connection.msgtype in self._converters and
                (connection.msgtype != IMAGE or connection.topic == self._depth_topic))

    def records(self, topics: Iterable[str] | None = None) -> Iterator[Record]:
        """Messages of the supported types in log-time order, converted to core types."""
        wanted = set(topics) if topics is not None else None
        connections = [
            c for c in self._reader.connections
            if (self._converts(c) or c.topic in self._as_read) and (wanted is None or c.topic in wanted)
        ]
        if wanted is not None:
            missing = wanted - {c.topic for c in connections}
            if missing:
                raise KeyError(
                    f'not in the log or not a supported type ({", ".join(SUPPORTED_TYPES)}; '
                    f'{VELODYNE_SCAN} with a Velodyne decoder): {sorted(missing)}')
        for connection, log_time_ns, raw in self._reader.messages(connections=connections):
            msg = self._reader.deserialize(raw, connection.msgtype)
            if self._converts(connection):
                msg = self._converters[connection.msgtype](msg)
            yield Record(connection.topic, int(log_time_ns), msg)
