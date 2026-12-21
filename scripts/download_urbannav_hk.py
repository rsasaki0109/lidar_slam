#!/usr/bin/env python3
"""Stream UrbanNav-HK-Medium-Urban-1 (Hong Kong, TST) into a small ROS 2 bag: LiDAR and IMU only.

UrbanNav (github.com/IPNL-POLYU/UrbanNavDataset, MIT License) records a car in the urban canyons of
Hong Kong, with buses and trucks all around. Its ROS 1 bag is 35 GB, mostly stereo images. This
reads it once from the download stream (no copy on disk) and keeps:

  - ``/velodyne_points`` (Velodyne HDL-32E, 10 Hz) as ``/velodyne_points``: x, y, z, intensity and
    the per-point ``time`` (s, relative to the stamp), float32, one point per ``--voxel`` voxel;
  - ``/imu/data`` (Xsens MTi 10, 400 Hz) as ``/imu/data``.

It also fetches the ground truth (NovAtel SPAN-CPT, 1 Hz) and writes it as TUM positions in a local
ENU frame at its first fix (``gt_enu_tum.txt``; the orientation is the yaw ``90 deg - heading``
of SPAN's heading, roll and pitch left 0). Extrinsics
(``extrinsic.yaml`` of the dataset): the LiDAR is 0.28 m above the IMU, axes aligned; the SPAN
reference point 0.14 m above the IMU.

  download_urbannav_hk.py OUT [--voxel 0.2] [--max-seconds N]

Output: OUT/bag (ROS 2, zstd), OUT/gt_raw.txt, OUT/gt_enu_tum.txt.
"""

import argparse
import math
import struct
import subprocess
import sys
from pathlib import Path

import numpy as np

from rosbags.rosbag2 import CompressionFormat, CompressionMode, Writer
from rosbags.typesys import Stores, get_typestore

BAG_URL = ('https://www.dropbox.com/s/mit5v1yo8pzh9xq/'
           'UrbanNav-HK_TST-20210517_sensors.bag?dl=1')
GT_URL = 'https://www.dropbox.com/s/twsvwftucoytfpc/UrbanNav_TST_GT_raw.txt?dl=1'
LIDAR_TOPIC = '/velodyne_points'
IMU_TOPIC = '/imu/data'
FLOAT32 = 7
OP_MESSAGE, OP_BAG_HEADER, OP_CHUNK, OP_CONNECTION = 2, 3, 5, 7


def header_fields(buf):
    """Fields of a ROS 1 bag record header."""
    out = {}
    i = 0
    while i < len(buf):
        (n,) = struct.unpack_from('<I', buf, i)
        key, value = bytes(buf[i + 4:i + 4 + n]).split(b'=', 1)
        out[key.decode()] = value
        i += 4 + n
    return out


def read_exact(stream, n):
    """Exactly n bytes from the stream (EOFError at its end)."""
    data = stream.read(n)
    while len(data) < n:
        more = stream.read(n - len(data))
        if not more:
            raise EOFError
        data += more
    return data


def records(buf):
    """(header, data) of each record in a chunk's body."""
    i = 0
    view = memoryview(buf)
    while i + 4 <= len(buf):
        (header_len,) = struct.unpack_from('<I', buf, i)
        header = header_fields(view[i + 4:i + 4 + header_len])
        (data_len,) = struct.unpack_from('<I', buf, i + 4 + header_len)
        start = i + 8 + header_len
        yield header, view[start:start + data_len]
        i = start + data_len


def stamp_ns(stamp):
    """Nanoseconds of a time message."""
    return int(stamp.sec) * 1_000_000_000 + int(stamp.nanosec)


def time_msg(types, ns):
    """ROS 2 time message of nanoseconds."""
    return types['builtin_interfaces/msg/Time'](sec=ns // 1_000_000_000,
                                                nanosec=ns % 1_000_000_000)


def thin(points, size):
    """One point per voxel (the first)."""
    if size <= 0:
        return points
    keys = np.floor(points[:, :3] / size).astype(np.int64)
    _, index = np.unique(keys, axis=0, return_index=True)
    return points[np.sort(index)]


def cloud_points(msg):
    """x, y, z, intensity, time (float32) of a ROS 1 PointCloud2, finite points only."""
    offsets = {f.name: f.offset for f in msg.fields}
    raw = np.frombuffer(bytes(msg.data), dtype=np.uint8).reshape(-1, msg.point_step)
    cols = [raw[:, offsets[n]:offsets[n] + 4].copy().view('<f4')[:, 0]
            for n in ('x', 'y', 'z', 'intensity', 'time')]
    points = np.stack(cols, axis=1)
    keep = np.isfinite(points[:, :3]).all(axis=1) & (np.abs(points[:, :3]).sum(axis=1) > 0)
    return points[keep]


def ros2_cloud(types, header, points):
    """ROS 2 PointCloud2 (x, y, z, intensity, time; float32) of the points."""
    fields = [types['sensor_msgs/msg/PointField'](name=n, offset=4 * k, datatype=FLOAT32, count=1)
              for k, n in enumerate(('x', 'y', 'z', 'intensity', 'time'))]
    data = np.ascontiguousarray(points, dtype='<f4')
    return types['sensor_msgs/msg/PointCloud2'](
        header=types['std_msgs/msg/Header'](stamp=time_msg(types, stamp_ns(header.stamp)),
                                            frame_id='velodyne'),
        height=1, width=len(data), fields=fields, is_bigendian=False, point_step=20,
        row_step=20 * len(data), data=np.frombuffer(data.tobytes(), dtype=np.uint8),
        is_dense=True)


def ros2_imu(types, msg):
    """ROS 2 Imu of a ROS 1 Imu message."""
    vector = types['geometry_msgs/msg/Vector3']
    q = msg.orientation
    return types['sensor_msgs/msg/Imu'](
        header=types['std_msgs/msg/Header'](stamp=time_msg(types, stamp_ns(msg.header.stamp)),
                                            frame_id='imu'),
        orientation=types['geometry_msgs/msg/Quaternion'](x=q.x, y=q.y, z=q.z, w=q.w),
        orientation_covariance=np.asarray(msg.orientation_covariance, float),
        angular_velocity=vector(x=msg.angular_velocity.x, y=msg.angular_velocity.y,
                                z=msg.angular_velocity.z),
        angular_velocity_covariance=np.asarray(msg.angular_velocity_covariance, float),
        linear_acceleration=vector(x=msg.linear_acceleration.x, y=msg.linear_acceleration.y,
                                   z=msg.linear_acceleration.z),
        linear_acceleration_covariance=np.asarray(msg.linear_acceleration_covariance, float))


def dms(deg, minute, sec):
    """Degrees of a degrees-minutes-seconds angle."""
    sign = -1.0 if float(deg) < 0 else 1.0
    return sign * (abs(float(deg)) + float(minute) / 60.0 + float(sec) / 3600.0)


def write_gt(raw_path, tum_path):
    """SPAN-CPT fixes (UTC time, lat/lon in D M S, ellipsoid height) as local ENU TUM rows."""
    rows = []
    for line in raw_path.read_text(encoding='utf-8').splitlines():
        v = line.split()
        if len(v) < 10:
            continue
        try:
            t = float(v[0])
            lat, lon, h = dms(*v[3:6]), dms(*v[6:9]), float(v[9])
            heading = float(v[18]) if len(v) > 18 else 90.0
        except ValueError:
            continue
        rows.append((t, lat, lon, h, heading))
    a, f = 6378137.0, 1 / 298.257223563
    e2 = f * (2 - f)

    def ecef(lat, lon, h):
        la, lo = math.radians(lat), math.radians(lon)
        n = a / math.sqrt(1 - e2 * math.sin(la) ** 2)
        return np.array([(n + h) * math.cos(la) * math.cos(lo),
                         (n + h) * math.cos(la) * math.sin(lo),
                         (n * (1 - e2) + h) * math.sin(la)])
    _, lat0, lon0, h0, _ = rows[0]
    origin = ecef(lat0, lon0, h0)
    la, lo = math.radians(lat0), math.radians(lon0)
    r = np.array([[-math.sin(lo), math.cos(lo), 0.0],
                  [-math.sin(la) * math.cos(lo), -math.sin(la) * math.sin(lo), math.cos(la)],
                  [math.cos(la) * math.cos(lo), math.cos(la) * math.sin(lo), math.sin(la)]])
    with open(tum_path, 'w', encoding='utf-8') as out:
        for t, lat, lon, h, heading in rows:
            e, n, u = r @ (ecef(lat, lon, h) - origin)
            yaw = math.radians(90.0 - heading)  # heading: clockwise from north
            out.write(f'{t:.3f} {e:.4f} {n:.4f} {u:.4f} 0 0 '
                      f'{math.sin(yaw / 2):.8f} {math.cos(yaw / 2):.8f}\n')
    return len(rows)


def main():
    """Download, convert and write the bag and the ground truth."""
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('out', type=Path)
    parser.add_argument('--voxel', type=float, default=0.2)
    parser.add_argument('--max-seconds', type=float, default=0.0,
                        help='stop after this much LiDAR time (0: the whole recording)')
    parser.add_argument('--bag-url', default=BAG_URL)
    parser.add_argument('--gt-url', default=GT_URL)
    args = parser.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)

    subprocess.run(['curl', '-sfL', '-o', str(args.out / 'gt_raw.txt'), args.gt_url], check=True)
    print('ground truth fixes:', write_gt(args.out / 'gt_raw.txt', args.out / 'gt_enu_tum.txt'))

    ros1 = get_typestore(Stores.ROS1_NOETIC)
    ros2 = get_typestore(Stores.ROS2_HUMBLE)
    types = ros2.types
    writer = Writer(args.out / 'bag', version=8)
    writer.set_compression(CompressionMode.MESSAGE, CompressionFormat.ZSTD)
    writer.open()
    lidar = writer.add_connection(LIDAR_TOPIC, 'sensor_msgs/msg/PointCloud2', typestore=ros2)
    imu = writer.add_connection(IMU_TOPIC, 'sensor_msgs/msg/Imu', typestore=ros2)

    curl = subprocess.Popen(['curl', '-sfL', args.bag_url], stdout=subprocess.PIPE,
                            bufsize=1 << 20)
    stream = curl.stdout
    if read_exact(stream, 13) != b'#ROSBAG V2.0\n':
        raise SystemExit('not a ROS 1 bag (v2.0)')
    topics = {}
    first_lidar = None
    scans = imus = 0
    done = False
    try:
        while not done:
            try:
                (header_len,) = struct.unpack('<I', read_exact(stream, 4))
            except EOFError:
                break
            header = header_fields(read_exact(stream, header_len))
            (data_len,) = struct.unpack('<I', read_exact(stream, 4))
            data = read_exact(stream, data_len)
            op = header['op'][0]
            if op != OP_CHUNK:
                continue
            if header['compression'] != b'none':
                raise SystemExit('compressed chunks are not handled')
            for inner, body in records(data):
                inner_op = inner['op'][0]
                if inner_op == OP_CONNECTION:
                    (conn,) = struct.unpack('<I', inner['conn'])
                    topics[conn] = inner['topic'].decode()
                    continue
                if inner_op != OP_MESSAGE:
                    continue
                topic = topics.get(struct.unpack('<I', inner['conn'])[0])
                if topic == IMU_TOPIC:
                    msg = ros1.deserialize_ros1(bytes(body), 'sensor_msgs/msg/Imu')
                    out = ros2_imu(types, msg)
                    writer.write(imu, stamp_ns(out.header.stamp),
                                 ros2.serialize_cdr(out, 'sensor_msgs/msg/Imu'))
                    imus += 1
                elif topic == LIDAR_TOPIC:
                    msg = ros1.deserialize_ros1(bytes(body), 'sensor_msgs/msg/PointCloud2')
                    t = stamp_ns(msg.header.stamp)
                    first_lidar = t if first_lidar is None else first_lidar
                    if args.max_seconds > 0 and (t - first_lidar) * 1e-9 > args.max_seconds:
                        done = True
                        break
                    out = ros2_cloud(types, msg.header, thin(cloud_points(msg), args.voxel))
                    writer.write(lidar, t, ros2.serialize_cdr(out, 'sensor_msgs/msg/PointCloud2'))
                    scans += 1
                    if scans % 500 == 0:
                        print(f'{scans} scans, {imus} IMU samples, '
                              f'{(t - first_lidar) * 1e-9:.0f} s', flush=True)
    finally:
        curl.kill()
        curl.wait()
        writer.close()
    print(f'wrote {scans} scans and {imus} IMU samples to {args.out / "bag"}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
