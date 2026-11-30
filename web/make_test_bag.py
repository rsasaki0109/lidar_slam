#!/usr/bin/env python3
"""Write small rosbag2 test bags for the browser demo's reader and doctor (web/README.md).

From the first scans of an LSWC2 clip (web/make_clip.py) it writes a sqlite3 bag, an MCAP bag, a
deflated .zip of the sqlite3 bag, and a sqlite3 bag whose clouds have no per-point time (which the
doctor must reject), each with a Livox-style sensor_msgs/msg/PointCloud2
(float32 x/y/z, float64 absolute "timestamp" in ns) on /livox/lidar and sensor_msgs/msg/Imu on
/livox/imu, so web/rosbag2_reader_check.js can read them without the 517 MB recording.

With --gnss-reference TUM (the clip's trajectory, e.g. web/demo_reference.tum) it also writes
test_gnss: a sqlite3 bag of the first 100 scans with a sensor_msgs/msg/NavSatFix on /gnss/fix at
10 Hz, the reference positions turned by GNSS_YAW_DEG and placed at GNSS_ORIGIN, so the page's
GNSS alignment (docs/demo/georef.js) must find that yaw and origin.

It also writes test_livox: the same scans as livox_ros_driver2/msg/CustomMsg (the Livox driver's
xfer_format 1), each point's offset_time in ns from the header stamp, which the page reads as
PointCloud2 (docs/demo/rosbag2_reader.js decodeLivoxCustomMsg).

  python3 web/make_test_bag.py CLIP.lswc2.gz OUT_DIR [--scans N] [--gnss-reference TUM]
"""

import argparse
import gzip
import json
import math
import struct
import zipfile
from pathlib import Path

import numpy as np
from rosbags.rosbag2 import StoragePlugin, Writer
from rosbags.typesys import Stores, get_types_from_msg, get_typestore

LIVOX_MSGS = {
    'livox_ros_driver2/msg/CustomPoint': (
        'uint32 offset_time\nfloat32 x\nfloat32 y\nfloat32 z\nuint8 reflectivity\nuint8 tag\nuint8 line\n'),
    'livox_ros_driver2/msg/CustomMsg': (
        'std_msgs/Header header\nuint64 timebase\nuint32 point_num\nuint8 lidar_id\nuint8[3] rsvd\n'
        'livox_ros_driver2/CustomPoint[] points\n'),
}


# Where the synthetic GNSS bag is (Tokyo Station) and how its ENU frame is turned from the
# odometry's (web/georef_check.mjs expects these).
GNSS_ORIGIN = (35.681236, 139.767125, 40.0)
GNSS_YAW_DEG = 30.0


def enu_to_geodetic(east: float, north: float, up: float, origin=GNSS_ORIGIN):
    """Inverse of graph_based_slam's geodeticToEnu (gnss_geometry.hpp) about origin."""
    a = 6378137.0
    f = 1.0 / 298.257223563
    e2 = 2.0 * f - f * f
    lat0 = math.radians(origin[0])
    curvature = 1.0 - e2 * math.sin(lat0) ** 2
    prime = a / math.sqrt(curvature)
    meridian = a * (1.0 - e2) / curvature ** 1.5
    return (origin[0] + math.degrees(north / meridian),
            origin[1] + math.degrees(east / (prime * math.cos(lat0))),
            origin[2] + up)


def gnss_fixes(reference: Path, t_end_ns: int):
    """Return 10 Hz NavSatFix samples (sec, nsec, lat, lon, alt) of the reference trajectory.

    The positions are turned by GNSS_YAW_DEG about the first pose, which lands on GNSS_ORIGIN.
    """
    rows = [[float(v) for v in line.split()[:4]] for line in reference.read_text().splitlines()
            if line.strip() and not line.startswith('#')]
    yaw = math.radians(GNSS_YAW_DEG)
    x0, y0, z0 = rows[0][1:4]
    fixes = []
    for t, x, y, z in rows:
        ns = int(round(t * 1e9))
        if ns > t_end_ns:
            break
        dx, dy = x - x0, y - y0
        east = math.cos(yaw) * dx - math.sin(yaw) * dy
        north = math.sin(yaw) * dx + math.cos(yaw) * dy
        fixes.append((ns // 1_000_000_000, ns % 1_000_000_000, *enu_to_geodetic(east, north, z - z0)))
    return fixes


def read_clip(path: Path, max_scans: int):
    blob = gzip.open(path).read()
    json_len = struct.unpack_from('<I', blob, 8)[0]
    header = json.loads(blob[12:12 + json_len])
    off = 12 + json_len
    imus = []
    for _ in range(header['n_imu']):
        sec, nsec = struct.unpack_from('<iI', blob, off)
        imus.append((sec, nsec, struct.unpack_from('<6d', blob, off + 8)))
        off += 56
    scans = []
    for _ in range(min(max_scans, header['n_scans'])):
        sec, nsec, n = struct.unpack_from('<iII', blob, off)
        off += 12
        cols = []
        for _ in range(4):
            z = np.frombuffer(blob, '<u2', n, off).astype(np.int32)
            off += 2 * n
            cols.append(np.cumsum((z >> 1) ^ -(z & 1)))
        xyz = np.stack(cols[:3], 1).astype(np.float32) * 0.01
        stamps = (sec * 1_000_000_000 + nsec) + cols[3].astype(np.float64) * 2000.0
        scans.append((sec, nsec, xyz, stamps))
    last = scans[-1][0] * 1_000_000_000 + scans[-1][1] + 200_000_000
    imus = [m for m in imus if m[0] * 1_000_000_000 + m[1] <= last]
    return imus, scans


def write_bag(out: Path, storage: StoragePlugin, imus, scans, point_time: bool = True, gnss=(),
              livox: bool = False) -> None:
    store = get_typestore(Stores.ROS2_HUMBLE)
    for name, text in LIVOX_MSGS.items():
        store.register(get_types_from_msg(text, name))
    Imu = store.types['sensor_msgs/msg/Imu']
    PointCloud2 = store.types['sensor_msgs/msg/PointCloud2']
    PointField = store.types['sensor_msgs/msg/PointField']
    Header = store.types['std_msgs/msg/Header']
    Time = store.types['builtin_interfaces/msg/Time']
    Vector3 = store.types['geometry_msgs/msg/Vector3']
    Quaternion = store.types['geometry_msgs/msg/Quaternion']
    NavSatFix = store.types['sensor_msgs/msg/NavSatFix']
    NavSatStatus = store.types['sensor_msgs/msg/NavSatStatus']
    layout = (('x', 0, 7), ('y', 4, 7), ('z', 8, 7)) + ((('timestamp', 12, 8),) if point_time else ())
    fields = [PointField(name=n, offset=o, datatype=t, count=1) for n, o, t in layout]
    events = [(s * 1_000_000_000 + ns, 'imu', (s, ns, v)) for s, ns, v in imus]
    events += [(s * 1_000_000_000 + ns, 'lidar', (s, ns, xyz, t)) for s, ns, xyz, t in scans]
    events += [(s * 1_000_000_000 + ns, 'gnss', (s, ns, lat, lon, alt)) for s, ns, lat, lon, alt in gnss]
    events.sort(key=lambda e: e[0])
    with Writer(out, version=8, storage_plugin=storage) as writer:
        lidar_type = 'livox_ros_driver2/msg/CustomMsg' if livox else PointCloud2.__msgtype__
        lidar = writer.add_connection('/livox/lidar', lidar_type, typestore=store)
        imu = writer.add_connection('/livox/imu', Imu.__msgtype__, typestore=store)
        fix = writer.add_connection('/gnss/fix', NavSatFix.__msgtype__, typestore=store) if gnss else None
        covariance = np.array([0.0004, 0.0, 0.0, 0.0, 0.0004, 0.0, 0.0, 0.0, 0.0009])
        zero9 = np.zeros(9)
        for stamp, kind, data in events:
            if kind == 'gnss':
                s, ns, lat, lon, alt = data
                msg = NavSatFix(header=Header(stamp=Time(sec=s, nanosec=ns), frame_id='gnss'),
                                status=NavSatStatus(status=2, service=1), latitude=lat, longitude=lon,
                                altitude=alt, position_covariance=covariance, position_covariance_type=2)
                writer.write(fix, stamp, store.serialize_cdr(msg, NavSatFix.__msgtype__))
            elif kind == 'imu':
                s, ns, v = data
                msg = Imu(header=Header(stamp=Time(sec=s, nanosec=ns), frame_id='livox_frame'),
                          orientation=Quaternion(x=0.0, y=0.0, z=0.0, w=1.0), orientation_covariance=zero9,
                          angular_velocity=Vector3(x=v[3], y=v[4], z=v[5]), angular_velocity_covariance=zero9,
                          linear_acceleration=Vector3(x=v[0], y=v[1], z=v[2]),
                          linear_acceleration_covariance=zero9)
                writer.write(imu, stamp, store.serialize_cdr(msg, Imu.__msgtype__))
            elif livox:
                s, ns, xyz, t = data
                write_livox(writer, lidar, store, Header(stamp=Time(sec=s, nanosec=ns), frame_id='livox_frame'),
                            s * 1_000_000_000 + ns, xyz, t, stamp)
            else:
                s, ns, xyz, t = data
                dtype = [('x', '<f4'), ('y', '<f4'), ('z', '<f4')] + ([('timestamp', '<f8')] if point_time else [])
                rec = np.zeros(len(xyz), dtype=dtype)
                rec['x'], rec['y'], rec['z'] = xyz[:, 0], xyz[:, 1], xyz[:, 2]
                if point_time:
                    rec['timestamp'] = t
                step = rec.dtype.itemsize
                msg = PointCloud2(header=Header(stamp=Time(sec=s, nanosec=ns), frame_id='livox_frame'),
                                  height=1, width=len(rec), fields=fields, is_bigendian=False,
                                  point_step=step, row_step=step * len(rec),
                                  data=np.frombuffer(rec.tobytes(), np.uint8), is_dense=True)
                writer.write(lidar, stamp, store.serialize_cdr(msg, PointCloud2.__msgtype__))


def write_livox(writer, connection, store, header, header_ns, xyz, t, stamp) -> None:
    """Write one scan as livox_ros_driver2/msg/CustomMsg (offset_time from the header stamp)."""
    CustomMsg = store.types['livox_ros_driver2/msg/CustomMsg']
    CustomPoint = store.types['livox_ros_driver2/msg/CustomPoint']
    offsets = np.round(t - header_ns).astype(np.int64)
    assert offsets.min() >= 0, 'points before the scan stamp'
    points = [CustomPoint(offset_time=int(o), x=float(p[0]), y=float(p[1]), z=float(p[2]),
                          reflectivity=k % 256, tag=0x10, line=k % 4)
              for k, (o, p) in enumerate(zip(offsets, xyz))]
    msg = CustomMsg(header=header, timebase=header_ns, point_num=len(points), lidar_id=0,
                    rsvd=np.zeros(3, np.uint8), points=points)
    writer.write(connection, stamp, store.serialize_cdr(msg, CustomMsg.__msgtype__))


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('clip')
    parser.add_argument('out_dir')
    parser.add_argument('--scans', type=int, default=40)
    parser.add_argument('--gnss-reference', type=Path, help='TUM trajectory of the clip; writes test_gnss')
    args = parser.parse_args()
    out = Path(args.out_dir)
    out.mkdir(parents=True, exist_ok=True)
    imus, scans = read_clip(Path(args.clip), args.scans)
    write_bag(out / 'test_sqlite3', StoragePlugin.SQLITE3, imus, scans)
    write_bag(out / 'test_mcap', StoragePlugin.MCAP, imus, scans)
    write_bag(out / 'test_no_point_time', StoragePlugin.SQLITE3, imus, scans, point_time=False)
    write_bag(out / 'test_livox', StoragePlugin.SQLITE3, imus, scans, livox=True)
    with zipfile.ZipFile(out / 'test_sqlite3.zip', 'w', zipfile.ZIP_DEFLATED) as z:
        for f in sorted((out / 'test_sqlite3').iterdir()):
            z.write(f, f'test_sqlite3/{f.name}')
    report = {'scans': len(scans), 'imu': len(imus)}
    if args.gnss_reference:
        imus, scans = read_clip(Path(args.clip), 100)
        last = scans[-1][0] * 1_000_000_000 + scans[-1][1]
        fixes = gnss_fixes(args.gnss_reference, last)
        write_bag(out / 'test_gnss', StoragePlugin.SQLITE3, imus, scans, gnss=fixes)
        report['gnss'] = {'scans': len(scans), 'fixes': len(fixes)}
    print(json.dumps(report))
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
