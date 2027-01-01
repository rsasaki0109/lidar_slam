"""Measure a recording's sensor setup from the recording itself.

Wrong units, a clock offset between the LiDAR and the IMU, and a wrong mounting rotation are what
most often breaks a map, and nothing in the topics or fields shows them. This check compares the
rotation the LiDAR sees (scan registration, no IMU) with the rotation the gyro integrates over the
same intervals:

* their size gives the gyro's unit (rad/s or deg/s),
* the shift in time at which they agree gives the clock offset,
* the rotation that maps one onto the other gives how the IMU sits relative to the LiDAR.

The mean specific force gives the accelerometer's unit, and the span of the point times against
the scan period gives theirs.

A quantity the motion does not determine is reported as undetermined, not guessed: a ground robot
turns about one axis only, which leaves the mounting's heading open. The position of the IMU
(the lever arm) is not estimated.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from pathlib import Path
from typing import Any

import numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation, Slerp

GRAVITY = 9.81
TIME_FIELDS = ('t', 'timestamp', 'time', 'stamps', 'offset_time')
# How far the setup may be off before it is reported.
MAX_CLOCK_OFFSET_S = 0.050
MAX_CLOCK_ERROR_DEG = 1.5  # what the offset turns the scan by in the recording's fast turns
MAX_ROTATION_DEG = 5.0
# A direction of the mounting rotation with a larger standard error than this is undetermined.
# Below it, a mounting turned by four times the error is told.
USABLE_ROTATION_SIGMA_DEG = 5.0
MAX_CLOCK_SIGMA_S = 0.010
SEARCH_S = 0.5
JACKKNIFE_BLOCKS = 8
# Scans between the poses compared, the first that leaves enough intervals. The error of a pose
# does not grow with the distance to the other, the rotation does.
SPANS = (4, 2, 1)
MIN_INTERVALS = 50
MAX_TURN_RAD_S = 1.0  # scan registration without an IMU mostly fails in faster turns

_DTYPES = {1: 'i1', 2: 'u1', 3: 'i2', 4: 'u2', 5: 'i4', 6: 'u4', 7: 'f4', 8: 'f8'}


# --------------------------------------------------------------------------- reading
@dataclass
class Scan:
    stamp: float  # header stamp, seconds
    points: np.ndarray  # (N, 3)
    raw_times: np.ndarray | None  # as recorded


def _stamp(header: Any) -> tuple[int, int]:
    return int(header.stamp.sec), int(header.stamp.nanosec)


def _scan(cloud: Any, origin: int, keep: int) -> Scan | None:
    """A PackedCloud with at most about ``keep`` points; None when it holds no usable points."""
    fields = {f.name: f for f in cloud.fields}
    names = [n for n in ('x', 'y', 'z') if n in fields]
    time_name = next((n for n in TIME_FIELDS if n in fields), None)
    if len(names) < 3:
        return None
    wanted = names + ([time_name] if time_name else [])
    order = '>' if cloud.is_bigendian else '<'
    dtype = np.dtype({'names': wanted, 'formats': [order + _DTYPES[fields[n].datatype] for n in wanted],
                      'offsets': [fields[n].offset for n in wanted], 'itemsize': cloud.point_step})
    data = np.frombuffer(bytes(cloud.data), dtype=dtype, count=cloud.width * cloud.height)
    points = np.stack([data[n].astype(np.float64) for n in 'xyz'], axis=1)
    distance = np.linalg.norm(points, axis=1)
    good = np.flatnonzero(np.isfinite(distance) & (distance > 0.7) & (distance < 100.0))
    if len(good) < 300:
        return None
    times = data[time_name].astype(np.float64) if time_name else None
    if len(good) > keep:
        good = good[np.linspace(0, len(good) - 1, keep).astype(int)]
    sec, nanosec = _stamp(cloud.header)
    return Scan((sec - origin) + nanosec * 1e-9, points[good], None if times is None else times[good])


@dataclass
class Imu:
    times: np.ndarray
    gyro: np.ndarray
    accel: np.ndarray


def read_imu(log: Any, topic: str) -> tuple[Imu, int]:
    rows = []
    origin = None
    for record in log.records([topic]):
        message = record.message
        sec, nanosec = _stamp(message.header)
        if origin is None:
            origin = sec
        rows.append([(sec - origin) + nanosec * 1e-9, *message.angular_velocity, *message.linear_acceleration])
    if len(rows) < 100:
        raise ValueError(f'{topic}: too few IMU messages ({len(rows)})')
    table = np.asarray(rows)
    table = table[np.argsort(table[:, 0], kind='stable')]
    table = table[np.r_[True, np.diff(table[:, 0]) > 0]]
    return Imu(table[:, 0], table[:, 1:4], table[:, 4:7]), origin


def choose_window(imu: Imu, length: float) -> tuple[float, float]:
    """The stretch of ``length`` seconds with the most rotation about its least excited axes.

    Turns too fast to register scans in, and the half second around them, do not count.
    """
    start, end = imu.times[0], imu.times[-1]
    if end - start <= length:
        return float(start), float(end)
    rate = np.linalg.norm(imu.gyro, axis=1)
    if np.percentile(rate, 95) > 10.0:  # rad/s would be a spin, so these are deg/s
        rate = np.radians(rate)
    scale = np.median(np.linalg.norm(imu.gyro, axis=1)) + 1e-9
    fast = np.r_[0, np.cumsum(rate > MAX_TURN_RAD_S)]
    near = np.searchsorted(imu.times, [imu.times - 0.5, imu.times + 0.5])
    slow = fast[near[1]] == fast[near[0]]
    best, choice = -1.0, float(start)
    for begin in np.arange(start, end - length + 1e-6, length / 8):
        inside = (imu.times >= begin) & (imu.times < begin + length)
        part = imu.gyro[inside & slow] / scale
        if len(part) < 50:
            continue
        values = np.linalg.eigvalsh(np.cov(part.T) * len(part) / inside.sum())
        # The error about an axis falls with the rotation about the two others.
        score = math.sqrt(max(values[0] + values[1], 0.0)) + 0.2 * math.sqrt(max(values[2], 0.0))
        if score > best:
            best, choice = score, float(begin)
    return choice, choice + length


def read_scans(log: Any, topic: str, origin: int, window: tuple[float, float], keep: int) -> list[Scan]:
    scans = []
    reader = log._reader
    connections = [c for c in reader.connections if c.topic == topic]
    # The log time can differ from the header stamp: find the window by the first message's.
    shift = None
    for connection, log_ns, raw in reader.messages(connections=connections):
        message = log._converters[connection.msgtype](reader.deserialize(raw, connection.msgtype))
        sec, nanosec = _stamp(message.header)
        shift = log_ns * 1e-9 - ((sec - origin) + nanosec * 1e-9)
        break
    if shift is None:
        return scans
    begin, stop = (int((w + shift) * 1e9) for w in (window[0] - 0.2, window[1] + 0.2))
    for connection, _, raw in reader.messages(connections=connections, start=begin, stop=stop):
        cloud = log._converters[connection.msgtype](reader.deserialize(raw, connection.msgtype))
        scan = _scan(cloud, origin, keep)
        if scan is not None and (not scans or scan.stamp > scans[-1].stamp):
            scans.append(scan)
    return scans


# --------------------------------------------------------------------------- point times
def check_point_times(scans: list[Scan]) -> dict[str, Any]:
    """The unit of the per-point times, from their span against the scan period.

    ``seconds``: how to turn a raw time into seconds; ``anchor``: 'relative' to the header stamp or
    'absolute'. ``read_as`` is the scan's length as RKO-LIO's automatic rule takes it.
    """
    period = float(np.median(np.diff([s.stamp for s in scans])))
    if scans[0].raw_times is None:
        return {'status': 'missing', 'period_s': period}
    span = float(np.median([np.ptp(s.raw_times) for s in scans]))
    if span <= 0.0:
        return {'status': 'constant', 'period_s': period}
    units = {'s': 1.0, 'ms': 1e-3, 'us': 1e-6, 'ns': 1e-9}
    fits = [(abs(math.log(span * f / period)), name) for name, f in units.items()]
    error, unit = min(fits)
    result: dict[str, Any] = {'period_s': period, 'unit': unit, 'span_s': span * units[unit]}
    if error > math.log(3.0):
        return {**result, 'status': 'unknown_unit'}
    read_as = span * (1e-9 if span > 100.0 else 1.0)
    first = float(np.median([s.raw_times.min() for s in scans])) * units[unit]
    return {**result, 'status': 'ok' if 0.5 < read_as / (span * units[unit]) < 2.0 else 'misread',
            'seconds': units[unit], 'anchor': 'relative' if abs(first) < 10 * period else 'absolute',
            'read_as_s': read_as}


def _point_offsets(scan: Scan, times: dict[str, Any], origin: int) -> np.ndarray:
    """Seconds of each point from the scan's header stamp (zeros when unknown)."""
    if scan.raw_times is None or 'seconds' not in times:
        return np.zeros(len(scan.points))
    values = scan.raw_times * times['seconds']
    if times['anchor'] == 'absolute':
        values = values - origin - scan.stamp
    return values


# --------------------------------------------------------------------------- LiDAR-only rotation
def _voxel(points: np.ndarray, size: float) -> np.ndarray:
    keys = np.floor(points / size).astype(np.int64)
    keys = (keys[:, 0] * 73856093) ^ (keys[:, 1] * 19349663) ^ (keys[:, 2] * 83492791)
    return np.unique(keys, return_index=True)[1]


def _exp(twist: np.ndarray) -> np.ndarray:
    pose = np.eye(4)
    pose[:3, :3] = Rotation.from_rotvec(twist[:3]).as_matrix()
    pose[:3, 3] = twist[3:]
    return pose


def _normals(points: np.ndarray, tree: cKDTree, k: int = 8) -> tuple[np.ndarray, np.ndarray]:
    _, index = tree.query(points, k=k, workers=-1)
    near = points[index]
    centred = near - near.mean(axis=1, keepdims=True)
    values, vectors = np.linalg.eigh(np.einsum('nki,nkj->nij', centred, centred) / k)
    flat = values[:, 0] < 0.05 * np.maximum(values[:, 1], 1e-9)
    return vectors[:, :, 0], flat


class LidarRotation:
    """Scan-to-local-map point-to-plane registration with a constant velocity within each scan."""

    def __init__(self, voxel: float, window: int = 12):
        self.voxel = voxel
        self.window = window
        self.maps: list[np.ndarray] = []
        self.poses: list[np.ndarray] = []
        self.times: list[float] = []
        self.quality: list[float] = []
        self._target: tuple[np.ndarray, cKDTree, np.ndarray, np.ndarray] | None = None

    @staticmethod
    def _deskew(points: np.ndarray, offsets: np.ndarray, twist: np.ndarray) -> np.ndarray:
        """Points at their own times, moved into the sensor's frame at offset 0."""
        turned = Rotation.from_rotvec(offsets[:, None] * twist[:3]).apply(points)
        return turned + offsets[:, None] * twist[3:]

    def _rebuild(self) -> None:
        points = np.concatenate(self.maps[-self.window:])
        points = points[_voxel(points, self.voxel * 0.5)]
        tree = cKDTree(points)
        normals, flat = _normals(points, tree)
        self._target = (points, tree, normals, flat)

    def add(self, time: float, points: np.ndarray, offsets: np.ndarray) -> None:
        """``time``: the reference time of the scan; ``offsets``: the points' times from it."""
        chosen = _voxel(points, self.voxel)
        points, offsets = points[chosen], offsets[chosen]
        if not self.poses:
            self.poses.append(np.eye(4))
            self.times.append(time)
            self.quality.append(1.0)
            self.maps.append(points)
            self._rebuild()
            return
        dt = time - self.times[-1]
        last = self.poses[-1]
        twist = np.zeros(6)
        if len(self.poses) > 1:
            step = np.linalg.inv(self.poses[-2]) @ last
            before = self.times[-1] - self.times[-2]
            twist = np.r_[Rotation.from_matrix(step[:3, :3]).as_rotvec(), step[:3, 3]] / before
        source = points[np.linspace(0, len(points) - 1, min(len(points), 2500)).astype(int)]
        times = offsets[np.linspace(0, len(points) - 1, min(len(points), 2500)).astype(int)]
        target, tree, normals, flat = self._target
        pose = last @ _exp(twist * dt)
        inliers = 0.0
        for iteration in range(20):
            body = self._deskew(source, times, twist)
            world = body @ pose[:3, :3].T + pose[:3, 3]
            reach = max(3.0 * self.voxel * (0.7 ** iteration), 0.8 * self.voxel)
            distance, index = tree.query(world, distance_upper_bound=reach, workers=-1)
            ok = np.isfinite(distance)
            ok[ok] &= flat[index[ok]]
            if ok.sum() < 60:
                break
            n = normals[index[ok]]
            residual = np.einsum('ij,ij->i', n, world[ok] - target[index[ok]])
            weight = 1.0 / (1.0 + (residual / (0.15 * self.voxel)) ** 2) ** 2
            local = n @ pose[:3, :3]
            jacobian = np.hstack([np.cross(body[ok], local), local])
            hessian = (jacobian * weight[:, None]).T @ jacobian + 1e-6 * np.eye(6)
            delta = -np.linalg.solve(hessian, (jacobian * weight[:, None]).T @ residual)
            pose = pose @ _exp(delta)
            step = np.linalg.inv(last) @ pose
            twist = np.r_[Rotation.from_matrix(step[:3, :3]).as_rotvec(), step[:3, 3]] / dt
            inliers = float(ok.mean())
            if iteration > 4 and np.linalg.norm(delta[:3]) < 1e-5 and np.linalg.norm(delta[3:]) < 1e-4:
                break
        self.poses.append(pose)
        self.times.append(time)
        self.quality.append(inliers)
        self.maps.append(self._deskew(points, offsets, twist) @ pose[:3, :3].T + pose[:3, 3])
        self._rebuild()


# --------------------------------------------------------------------------- comparison
class _Gyro:
    """The gyro's integrated orientation, looked up at any time."""

    def __init__(self, times: np.ndarray, gyro: np.ndarray):
        steps = 0.5 * (gyro[1:] + gyro[:-1]) * np.diff(times)[:, None]
        quaternions = np.empty((len(times), 4))
        current = Rotation.identity()
        quaternions[0] = current.as_quat()
        for i, step in enumerate(Rotation.from_rotvec(steps)):
            current = current * step
            quaternions[i + 1] = current.as_quat()
        self.slerp = Slerp(times, Rotation.from_quat(quaternions))
        self.start, self.end = times[0], times[-1]

    def steps(self, begin: np.ndarray, end: np.ndarray) -> np.ndarray:
        begin, end = (np.clip(v, self.start, self.end) for v in (begin, end))
        return (self.slerp(begin).inv() * self.slerp(end)).as_rotvec()


def _fit(lidar: np.ndarray, gyro: np.ndarray, mirror: bool = False) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Robust rotation R and offset b with ``lidar = R gyro + b``; also the residuals."""
    weight = np.ones(len(lidar))
    rotation = np.eye(3)
    for _ in range(8):
        total = weight.sum()
        a, b = (weight @ lidar) / total, (weight @ gyro) / total
        u, _, vt = np.linalg.svd(((lidar - a) * weight[:, None]).T @ (gyro - b))
        sign = np.linalg.det(u @ vt) * (-1.0 if mirror else 1.0)
        rotation = u @ np.diag([1.0, 1.0, sign]) @ vt
        offset = a - rotation @ b
        residual = lidar - gyro @ rotation.T - offset
        size = np.linalg.norm(residual, axis=1)
        scale = 1.5 * np.median(size) + 1e-6
        weight = 1.0 / (1.0 + (size / (2.0 * scale)) ** 2) ** 2
    return rotation, offset, residual


def _cost(residual: np.ndarray) -> float:
    """A robust mean square of the residuals."""
    size = np.sum(residual ** 2, axis=1)
    limit = 9.0 * np.median(size) + 1e-12
    return float(np.minimum(size, limit).mean())


def compare(times: np.ndarray, poses: np.ndarray, quality: np.ndarray, imu: Imu) -> dict[str, Any]:
    """Unit, clock offset and mounting rotation from the LiDAR's poses and the gyro."""
    rotations = Rotation.from_matrix(poses[:, :3, :3])
    period = float(np.median(np.diff(times)))
    # Against the log's usual share: sparse or cluttered scans match less without being wrong.
    aligned = quality[1:] > max(0.1, 0.6 * float(np.median(quality[1:])))
    usable = aligned & (np.diff(times) < 2.5 * period)
    usable &= (times[:-1] > imu.times[0] + SEARCH_S) & (times[1:] < imu.times[-1] - SEARCH_S)
    result: dict[str, Any] = {'registered': float(np.mean(aligned)), 'matched_share': float(np.median(quality[1:]))}
    broken = np.r_[0, np.cumsum(~usable)]
    for scans in SPANS:
        good = broken[scans:] == broken[:-scans]
        if good.sum() >= MIN_INTERVALS:
            break
    result.update(intervals=int(good.sum()), interval_scans=scans)
    if good.sum() < MIN_INTERVALS:
        return {**result, 'status': 'too_few_scans'}
    steps = (rotations[:-1].inv() * rotations[1:]).as_rotvec()[usable] / np.diff(times)[usable, None]
    rate_lidar = np.sqrt(np.mean(np.sum(steps ** 2, axis=1)))
    lidar = (rotations[:-scans].inv() * rotations[scans:]).as_rotvec()[good]
    begin, end = times[:-scans][good], times[scans:][good]
    part = (imu.times > begin[0] - SEARCH_S - 0.1) & (imu.times < end[-1] + SEARCH_S + 0.1)
    result['rotation_rate_rad_s'] = float(rate_lidar)
    result['fast_turn_rad_s'] = float(np.percentile(np.linalg.norm(steps, axis=1), 95))
    if rate_lidar < 0.03:
        return {**result, 'status': 'no_rotation'}
    gyro = imu.gyro[part]
    ratio = float(np.sqrt(np.mean(np.sum((gyro - np.median(gyro, axis=0)) ** 2, axis=1))) / rate_lidar)
    result['gyro_unit'] = 'deg/s' if ratio > 15.0 else 'rad/s'
    result['gyro_ratio'] = ratio
    if result['gyro_unit'] == 'deg/s':
        gyro = np.radians(gyro)
    gyro = _Gyro(imu.times[part], gyro)

    def score(shift: float) -> float:
        # Either hand: with a flipped axis the proper rotation has no clear best time.
        steps = gyro.steps(begin + shift, end + shift)
        return min(_cost(_fit(lidar, steps)[2]), _cost(_fit(lidar, steps, True)[2]))
    grid = np.arange(-SEARCH_S, SEARCH_S + 1e-9, 0.01)
    costs = np.array([score(s) for s in grid])
    fine = np.arange(-0.012, 0.0121, 0.002) + grid[np.argmin(costs)]
    fine = fine[np.abs(fine) <= SEARCH_S]
    values = np.array([score(s) for s in fine])
    at = int(np.clip(np.argmin(values), 1, len(fine) - 2))
    curve = values[at - 1] - 2 * values[at] + values[at + 1]
    shift = float(fine[at] + (0.5 * (values[at - 1] - values[at + 1]) / curve * 0.002 if curve > 0 else 0.0))
    steps = gyro.steps(begin + shift, end + shift)
    rotation, offset, residual = _fit(lidar, steps)
    noise = math.sqrt(_cost(residual) / 3.0)  # per axis, rad

    # Explained share of the rotation: near 1 when the two sensors saw the same motion.
    result['agreement'] = 1.0 - _cost(residual) / max(
        float(np.mean(np.sum((lidar - np.median(lidar, axis=0)) ** 2, axis=1))), 1e-12)
    mirrored = _cost(_fit(lidar, steps, True)[2])
    result['mirror_ratio'] = float(mirrored / max(_cost(residual), 1e-12))

    # Standard errors from how much the answer moves when a stretch of the recording is left out
    # (a block jackknife). The formal errors are far too small: registration errors last for many
    # scans, such as a wall seen at a slant or a bend in the scan.
    blocks = np.array_split(np.arange(len(lidar)), JACKKNIFE_BLOCKS)
    turns, shifts = [], []
    reach = np.arange(-0.03, 0.0301, 0.01)
    tried = shift + reach
    near_steps = [gyro.steps(begin + s, end + s) for s in tried]
    for block in blocks:
        rest = np.ones(len(lidar), bool)
        rest[block] = False
        partial = _fit(lidar[rest], steps[rest])[0]
        turns.append(Rotation.from_matrix(partial @ rotation.T).as_rotvec())
        costs = [_cost(_fit(lidar[rest], other[rest])[2]) for other in near_steps]
        bend, slope, _ = np.polyfit(reach, costs, 2)
        shifts.append(float(np.clip(-slope / (2 * bend), -SEARCH_S, SEARCH_S)) if bend > 0 else SEARCH_S)
    count = len(blocks)
    spread = np.asarray(turns) - np.mean(turns, axis=0)
    # Plus the formal error, which covers an axis with next to no rotation about the others.
    centred = lidar - lidar.mean(axis=0)
    moment = centred.T @ centred
    information = np.trace(moment) * np.eye(3) - moment
    covariance = (count - 1) / count * spread.T @ spread + np.linalg.inv(information / noise ** 2 + 1e-6 * np.eye(3))
    variances, axes = np.linalg.eigh(covariance)
    sigma = np.degrees(np.sqrt(variances))
    clock_sigma = math.sqrt((count - 1) / count * float(np.sum((np.asarray(shifts) - np.mean(shifts)) ** 2)))
    result.update({
        'status': ('mirrored' if result['mirror_ratio'] < 0.25 else
                   'measured' if result['agreement'] > 0.8 else 'disagree'),
        'clock_offset_s': shift,
        'clock_sigma_s': clock_sigma,
        'rotation_imu_to_lidar': rotation.tolist(),
        'rotation_sigma_deg': sigma.tolist(),
        'rotation_axes_lidar': axes.T.tolist(),
        'gyro_bias_rad_s': (-rotation.T @ offset / float(np.mean(end - begin))).tolist(),
        'noise_deg': math.degrees(noise),
    })
    return result


def rotation_difference(measured: np.ndarray, configured: np.ndarray, result: dict[str, Any]) -> dict[str, float]:
    """How far the configured IMU-to-LiDAR rotation is from the measured one, in the determined
    directions only."""
    error = np.degrees(Rotation.from_matrix(np.asarray(configured) @ np.asarray(measured).T).as_rotvec())
    axes, sigma = np.asarray(result['rotation_axes_lidar']), np.asarray(result['rotation_sigma_deg'])
    known = sigma < USABLE_ROTATION_SIGMA_DEG
    if known.all():
        return {'difference_deg': float(np.linalg.norm(error)), 'determined_axes': 3}
    if not known.any():
        return {'difference_deg': float('nan'), 'determined_axes': 0}
    # Only the direction of the one axis the platform turned about is known in both frames.
    free = axes[int(np.argmax(sigma))]
    turned = np.asarray(configured) @ np.asarray(measured).T @ free
    angle = math.degrees(math.acos(float(np.clip(turned @ free, -1.0, 1.0))))
    return {'difference_deg': angle, 'determined_axes': int(known.sum())}


def measure(log_path: str | Path, lidar_topic: str, imu_topic: str, seconds: float = 40.0,
            points: int = 20000, depth: dict[str, Any] | None = None) -> dict[str, Any]:
    """``depth``: the ``depth_camera.*`` settings when ``lidar_topic`` has depth images."""
    from lidarslam.io import SensorLog

    with SensorLog(log_path, depth=None if depth is None else (lidar_topic, depth)) as log:
        imu, origin = read_imu(log, imu_topic)
        window = choose_window(imu, seconds)
        scans = read_scans(log, lidar_topic, origin, window, points)
    return measure_data(imu, origin, scans)


def lidar_motion(origin: int, scans: list[Scan], times: dict[str, Any]) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Times, poses and matched shares of the scans, registered without an IMU."""
    size = float(np.median([np.median(np.linalg.norm(s.points, axis=1)) for s in scans[::10]]))
    odometry = LidarRotation(voxel=float(np.clip(size / 20.0, 0.1, 0.6)))
    for scan in scans:
        offsets = _point_offsets(scan, times, origin)
        middle = float(np.median(offsets))
        odometry.add(scan.stamp + middle, scan.points, offsets - middle)
    return np.asarray(odometry.times), np.asarray(odometry.poses), np.asarray(odometry.quality)


def measure_data(imu: Imu, origin: int, scans: list[Scan],
                 motion: tuple[np.ndarray, np.ndarray, np.ndarray] | None = None) -> dict[str, Any]:
    force = float(np.median(np.linalg.norm(imu.accel, axis=1)))
    result: dict[str, Any] = {
        'accel_median': force,
        'accel_unit': ('m/s^2' if 8.0 < force < 12.0 else 'g' if 0.8 < force < 1.2 else 'unknown'),
        'scans': len(scans),
    }
    if len(scans) < 50:
        return {**result, 'status': 'too_few_scans'}
    result['window_s'] = [scans[0].stamp - imu.times[0], scans[-1].stamp - imu.times[0]]
    result['point_times'] = times = check_point_times(scans)
    result.update(compare(*(motion or lidar_motion(origin, scans, times)), imu))
    return result


# --------------------------------------------------------------------------- what to do about it
def _axis_aligned(rotation: np.ndarray, limit_deg: float) -> np.ndarray | None:
    """The mounting in right angles that ``rotation`` is within ``limit_deg`` of, if any."""
    nearest = np.rint(rotation)
    if abs(np.linalg.det(nearest) - 1.0) > 1e-6 or np.abs(nearest).sum() != 3:
        return None
    angle = np.degrees(Rotation.from_matrix(nearest @ rotation.T).magnitude())
    return nearest if angle < limit_deg else None


def _quaternion(rotation: np.ndarray) -> str:
    quaternion = Rotation.from_matrix(rotation).as_quat()
    return '[' + ', '.join(f'{v + 0.0:.4f}' for v in quaternion * (1.0 if quaternion[3] >= 0 else -1.0)) + ']'


def findings(result: dict[str, Any], configured: np.ndarray | None = None,
             params: dict[str, Any] | None = None) -> list[dict[str, str]]:
    """What in the setup would break the map, most basic first, each with its fix.

    ``configured``: the IMU-to-LiDAR rotation the run would use (identity when not given, as
    without extrinsics). ``params``: the run's odometry parameters; what they already correct is
    no finding.
    """
    params = params or {}
    found: list[dict[str, str]] = []

    def add(code: str, message: str, fix: str) -> None:
        found.append({'code': code, 'message': message, 'fix': fix})

    accel_set = params.get('imu_acceleration_unit', 'mps2')
    if result['accel_unit'] == 'g' and accel_set == 'mps2':
        add('ACCEL_IN_G', f'The IMU gives acceleration in g (gravity reads {result["accel_median"]:.2f}), not m/s^2.',
            'Set imu_acceleration_unit: g')
    elif result['accel_unit'] == 'm/s^2' and accel_set == 'g':
        add('ACCEL_NOT_IN_G', 'imu_acceleration_unit is g, but the IMU gives m/s^2.', 'Set imu_acceleration_unit: mps2')
    elif result['accel_unit'] == 'unknown':
        add('ACCEL_SCALE', f'Gravity reads {result["accel_median"]:.2f}, neither 9.81 m/s^2 nor 1 g.',
            'Check the unit and scale of linear_acceleration.')
    points = result.get('point_times', {})
    multiplier = float(params.get('lidar_timestamps.multiplier_to_seconds', 0) or 0)
    if multiplier and 'seconds' in points:
        if not 0.5 < multiplier / points['seconds'] < 2:
            add('POINT_TIME_UNIT', f'The point times are in {points["unit"]}, but '
                f'lidar_timestamps.multiplier_to_seconds is {multiplier:g}.',
                f'Set lidar_timestamps.multiplier_to_seconds: {points["seconds"]:g}')
    elif points.get('status') == 'misread':
        add('POINT_TIME_UNIT', f'The point times are in {points["unit"]}; a scan of {points["span_s"] * 1e3:.0f} ms would be '
            f'taken as {points["read_as_s"] * 1e3:.3g} ms, so its points are placed as if at other times.',
            f'Set lidar_timestamps.multiplier_to_seconds: {points["seconds"]:g}')
    elif params.get('deskew') is False and points.get('status') in ('constant', 'missing'):
        pass  # taken as measured at once, as a depth camera's are
    elif points.get('status') == 'constant':
        add('POINT_TIME_CONSTANT', 'All points of a scan have the same time.',
            'Turn per-point timestamps on in the LiDAR driver; motion within a scan cannot be corrected without them.')
    elif points.get('status') == 'unknown_unit':
        add('POINT_TIME_UNIT', 'The span of the point times fits the scan period in none of s, ms, us, ns.',
            'Check the point time field of the LiDAR driver.')
    elif points.get('status') == 'missing':
        add('POINT_TIME_MISSING', 'The points have no time field.',
            'Turn per-point timestamps on in the LiDAR driver. A depth camera has none: set deskew: false.')
    if 'gyro_unit' not in result:
        return found
    if result['gyro_unit'] == 'deg/s':
        add('GYRO_IN_DEG', f'The gyro reads {result["gyro_ratio"]:.0f} times the rotation the LiDAR sees: it is in deg/s, not rad/s.',
            'Multiply angular_velocity by 0.0174533.')
    if result['status'] == 'mirrored':
        add('IMU_AXIS_FLIPPED', 'The gyro matches the LiDAR only when mirrored: one axis has the wrong sign, or two are swapped.',
            'Correct the sign or order of the IMU axes in its driver; no mounting rotation can.')
        return found
    if result['status'] != 'measured':
        add('SENSORS_DISAGREE', f'The gyro and the LiDAR do not see the same rotation (agreement {result.get("agreement", 0):.2f}).',
            'Check that both topics are from the same rig and that their stamps overlap.')
        return found
    shift, sigma = result['clock_offset_s'], result['clock_sigma_s']
    already = float(params.get('lidar_timestamps.offset_seconds', 0) or 0)
    left = shift - already
    turned = math.degrees(abs(left) * result['fast_turn_rad_s'])
    if sigma < MAX_CLOCK_SIGMA_S and abs(left) > 3 * sigma and (
            abs(left) > MAX_CLOCK_OFFSET_S or turned > MAX_CLOCK_ERROR_DEG):
        add('CLOCK_OFFSET', f'The LiDAR stamps are {abs(shift) * 1e3:.0f} ms {"behind" if shift > 0 else "ahead of"} the IMU\'s '
            f'(+-{sigma * 1e3:.0f} ms){f", {already * 1e3:.0f} ms of it corrected" if already else ""}, {turned:.1f} deg in this recording\'s fast turns.',
            f'Set lidar_timestamps.offset_seconds: {shift:.3f}')
    measured = np.asarray(result['rotation_imu_to_lidar'])
    reference = np.eye(3) if configured is None else np.asarray(configured)
    difference = rotation_difference(measured, reference, result)
    known = [s for s in result['rotation_sigma_deg'] if s < USABLE_ROTATION_SIGMA_DEG]
    if known and difference['difference_deg'] > max(MAX_ROTATION_DEG, 4 * max(known)):
        angle = f'{difference["difference_deg"]:.0f} deg'
        message = (f'The IMU is turned {angle} from what the extrinsics say.' if configured is not None else
                   f'The IMU is turned {angle} to the LiDAR; no extrinsics were given (--params) that say so.')
        if len(known) == 3:
            square = _axis_aligned(measured, MAX_ROTATION_DEG)
            use = measured if square is None else square
            add('IMU_ROTATION', message, f'With the LiDAR as base, start extrinsic_imu2base_quat_xyzw_xyz with {_quaternion(use)}')
        else:
            add('IMU_ROTATION', message + ' The platform turned about one axis only, so the full rotation is open.',
                'Check the mounting, or record a few seconds with the rig tilted by hand in every direction.')
    return found


def undetermined(result: dict[str, Any]) -> list[str]:
    """What this recording could not tell."""
    if 'rotation_sigma_deg' not in result:
        return ['gyro unit, clock offset, mounting rotation'] if 'gyro_unit' not in result else [
            'clock offset, mounting rotation']
    left = []
    if result['clock_sigma_s'] >= MAX_CLOCK_SIGMA_S:
        left.append('clock offset')
    if max(result['rotation_sigma_deg']) >= USABLE_ROTATION_SIGMA_DEG:
        left.append('mounting rotation')
    return left


def choose_topics(log: Any, lidar_topic: str | None, imu_topic: str | None) -> tuple[str, str]:
    """The given topics, else the LiDAR and IMU topics with the most messages.

    A depth image topic has to be given: a camera has other images as well.
    """
    from lidarslam.depth_camera import IMAGE
    from lidarslam.io import IMU, LIDAR_TYPES

    topics = {t.name: t for t in log.topics()}
    chosen = []
    for given, types, what in ((lidar_topic, LIDAR_TYPES, 'LiDAR'), (imu_topic, (IMU,), 'IMU')):
        if what == 'LiDAR' and given in topics:
            types = (*types, IMAGE)
        fitting = [t for t in topics.values() if t.msgtype in types]
        if given is not None:
            if given not in {t.name for t in fitting}:
                raise ValueError(f'{given}: not a {what} topic of this recording')
            chosen.append(given)
        elif fitting:
            # A PointCloud2 before a Livox CustomMsg of the same scans, which reads far slower.
            chosen.append(max(fitting, key=lambda t: (types.index(t.msgtype) == 0, t.count)).name)
        else:
            raise ValueError(f'no {what} topic in this recording')
    return chosen[0], chosen[1]


def configured_rotation(params: dict[str, Any]) -> np.ndarray | None:
    """IMU-to-LiDAR rotation of a parameter file's extrinsics; None when it has none."""
    turns = []
    for sensor in ('imu', 'lidar'):
        values = params.get(f'extrinsic_{sensor}2base_quat_xyzw_xyz')
        if not values:
            return None
        turns.append(Rotation.from_quat([float(v) for v in values[:4]]))
    return (turns[1].inv() * turns[0]).as_matrix()


def describe(result: dict[str, Any], found: list[dict[str, str]]) -> str:
    lines = [f'Setup check: {len(found)} problem{"" if len(found) == 1 else "s"} found' if found
             else 'Setup check: no problem found']
    for item in found:
        lines += [f'  [{item["code"]}] {item["message"]}', f'    Fix: {item["fix"]}']
    if 'clock_offset_s' in result:
        lines.append(f'  Clock offset {result["clock_offset_s"] * 1e3:+.0f} ms (+-{result["clock_sigma_s"] * 1e3:.0f}), '
                     f'mounting rotation known to {max(result["rotation_sigma_deg"]):.1f} deg.')
    left = undetermined(result)
    if left:
        lines.append(f'  Not determined, for lack of rotation in the recording: {"; ".join(left)}.')
    lines.append('  Not checked: where the IMU sits relative to the LiDAR (the translation).')
    return '\n'.join(lines)


def run(log_path: str | Path, lidar_topic: str | None = None, imu_topic: str | None = None,
        params: dict[str, Any] | None = None, seconds: float = 40.0) -> tuple[dict[str, Any], list[dict[str, str]]]:
    from lidarslam import depth_camera
    from lidarslam.io import SensorLog

    params = params or {}
    with SensorLog(log_path) as log:
        lidar, imu = choose_topics(log, lidar_topic or params.get('lidar_topic'), imu_topic or params.get('imu_topic'))
        images = any(t.name == lidar and t.msgtype == depth_camera.IMAGE for t in log.topics())
    result = measure(log_path, lidar, imu, seconds,
                     depth=depth_camera.split_parameters(params)[0] if images else None)
    if images:
        params = {**params, 'deskew': False}
    return {'lidar_topic': lidar, 'imu_topic': imu, **result}, findings(result, configured_rotation(params), params)
