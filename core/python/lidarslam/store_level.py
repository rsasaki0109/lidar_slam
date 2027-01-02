"""The vertical of a session from its IMU, to make the map of a new store level.

A session's odometry frame is level only as far as the first IMU samples tell. Started while
moving, it was 2 to 9 degrees off the vertical on most recordings measured, and as the first
session of a store it tilts the whole map with it. Over the whole session the vertical is known
much better: the accelerometer, turned into the odometry frame, adds up to gravity plus the change
of velocity, which the odometry measures, too.

:func:`estimate` solves that for the vertical and a constant accelerometer bias (which also takes
up most of a small error of the IMU's mounting), in spans of ``SPAN_S``. The shape of the
trajectory is not changed, unlike with the backend's ``imu_smoothing``: the session is turned as a
whole. It stays as it is when the estimate is not to be trusted: the vertical of each half of the
session must be nearer to that of the whole than the frame's own z is.
"""

from __future__ import annotations

from array import array
from pathlib import Path
from typing import Any

import numpy as np
from scipy.spatial.transform import Rotation, Slerp

GRAVITY = 9.81
BIN_NS = 20_000_000  # the samples are kept as means over 20 ms: 6 MB an hour
MAX_GAP_S = 0.1
MIN_SECONDS = 60.0
MIN_COVERED = 0.8  # of the session, by IMU samples without a gap
SPAN_S = 5.0
VELOCITY_HALF_WINDOW_S = 0.3
VELOCITY_SIGMA = 0.1  # m/s, of the change of velocity over a span
BIAS_SIGMA = 0.2  # m/s^2
GRAVITY_SIGMA = 0.005  # m/s^2
ITERATIONS = 8
MAX_TILT_DEG = 30.0  # the odometry starts nearer to the vertical than this (18 at most, measured)
MAX_BIAS = 1.0  # m/s^2: no IMU has more, the mounting or the clock is wrong


class Accelerometer:
    """The accelerometer of a session, as means over ``BIN_NS``."""

    def __init__(self):
        self._rows = array('d')
        self._bin = None
        self._sum = np.zeros(4)
        self._count = 0
        self._origin = 0

    def add(self, imu: Any) -> None:
        ns = int(imu.header.stamp.sec) * 10**9 + int(imu.header.stamp.nanosec)
        a = imu.linear_acceleration
        values = (a.x, a.y, a.z) if hasattr(a, 'x') else a
        if self._bin is None:
            self._origin = ns
        number = (ns - self._origin) // BIN_NS
        if number != self._bin:
            self._close()
            self._bin = number
        self._sum += ((ns - self._origin) * 1e-9, *values)
        self._count += 1

    def _close(self) -> None:
        if self._count:
            self._rows.extend(self._sum / self._count)
        self._sum[:] = 0.0
        self._count = 0

    def samples(self) -> np.ndarray:
        """Seconds and acceleration in the IMU's frame (N x 4), increasing."""
        self._close()
        rows = np.array(self._rows).reshape(-1, 4)
        rows = rows[np.isfinite(rows).all(axis=1)]
        rows[:, 0] += self._origin * 1e-9
        return rows[np.r_[True, np.diff(rows[:, 0]) > 0]] if len(rows) else rows


def angle_deg(a: np.ndarray, b: np.ndarray) -> float:
    return float(np.degrees(np.arctan2(np.linalg.norm(np.cross(a, b)), np.dot(a, b))))


def _increasing(tum: np.ndarray) -> np.ndarray:
    return tum[np.r_[True, np.diff(tum[:, 0]) > 0]] if len(tum) else tum


def _solve(odometry: np.ndarray, samples: np.ndarray,
           imu2base) -> tuple[np.ndarray, np.ndarray, float]:
    """The vertical in the odometry's frame (unit), the accelerometer's bias and the share of the
    time with samples."""
    t = odometry[:, 0]
    samples = samples[(samples[:, 0] > t[0]) & (samples[:, 0] < t[-1])]
    if len(samples) < 2:
        raise ValueError('no IMU samples')
    body = Rotation.from_quat(odometry[:, 4:8])
    position = odometry[:, 1:4] + body.apply(imu2base[4:])
    world = (Slerp(t, body)(samples[:, 0]) * Rotation.from_quat(imu2base[:4])).as_matrix()
    force = np.einsum('nij,nj->ni', world, samples[:, 1:])
    dt = np.diff(samples[:, 0], append=samples[-1, 0])
    dt[dt > MAX_GAP_S] = 0.0
    spans = max(1, int((t[-1] - t[0]) / SPAN_S))
    edges = np.linspace(samples[0, 0], samples[-1, 0], spans + 1)
    begin = np.clip(edges - VELOCITY_HALF_WINDOW_S, t[0], t[-1])
    end = np.clip(edges + VELOCITY_HALF_WINDOW_S, t[0], t[-1])
    velocity = np.stack([np.interp(end, t, position[:, c]) - np.interp(begin, t, position[:, c])
                         for c in range(3)], axis=1) / (end - begin)[:, None]
    span = np.clip(np.searchsorted(edges, samples[:, 0], 'right') - 1, 0, spans - 1)

    def total(values: np.ndarray) -> np.ndarray:
        return np.bincount(span, values * dt, spans)

    covered = total(np.ones(len(dt)))
    turned = np.stack([np.stack([total(world[:, i, j]) for j in range(3)], axis=1)
                       for i in range(3)], axis=1)
    # Per span: the sum of the force = gravity * time + the turned bias + the change of velocity.
    left = np.concatenate([np.eye(3)[None] * covered[:, None, None], turned], axis=2)
    right = np.stack([total(force[:, c]) for c in range(3)], axis=1) - np.diff(velocity, axis=0)
    # A span with a gap does not hold: the velocity changed during it, too.
    use = covered > 0.95 * np.diff(edges)
    if not use.any():
        raise ValueError('the IMU has gaps everywhere')
    left, right = left[use], right[use]
    weight = np.ones(len(left))
    prior = np.c_[np.zeros((3, 3)), np.eye(3) / BIAS_SIGMA]
    solution = None
    for _ in range(ITERATIONS):
        scale = np.repeat(weight, 3) / VELOCITY_SIGMA
        rows = [left.reshape(-1, 6) * scale[:, None], prior]
        values = [right.reshape(-1) * scale, np.zeros(3)]
        if solution is not None:
            up = solution[:3] / np.linalg.norm(solution[:3])
            rows.append(np.r_[up, 0., 0., 0.][None] / GRAVITY_SIGMA)
            values.append([GRAVITY / GRAVITY_SIGMA])
        solution = np.linalg.lstsq(np.concatenate(rows), np.concatenate(values), rcond=None)[0]
        residual = np.linalg.norm(right - left @ solution, axis=1)
        typical = max(float(np.median(residual)), 1e-3)
        weight = 1.0 / np.sqrt(1.0 + (residual / (2.0 * typical)) ** 2)
    return (solution[:3] / np.linalg.norm(solution[:3]), solution[3:],
            float(dt.sum() / (t[-1] - t[0])))


def estimate(odometry: np.ndarray, samples: np.ndarray, imu2base=None) -> dict[str, Any]:
    """The vertical in the frame of ``odometry`` (N x 8: seconds, x, y, z, qx, qy, qz, qw of the
    base), from accelerometer ``samples`` (N x 4: seconds, x, y, z in m/s^2 or g) of an IMU at
    ``imu2base`` ([qx, qy, qz, qw, x, y, z]). ``up`` is None when it cannot be told (``reason``);
    ``tilt_deg`` is the angle from the frame's z, ``halves_deg`` how far the vertical of either
    half of the session is from ``up``."""
    imu2base = np.array([0., 0., 0., 1., 0., 0., 0.] if imu2base is None else imu2base, float)
    odometry = _increasing(np.asarray(odometry, dtype=float))
    samples = np.asarray(samples, dtype=float)
    if len(odometry) < 4 or odometry[-1, 0] - odometry[0, 0] < MIN_SECONDS:
        return {'up': None, 'reason': f'the session is shorter than {MIN_SECONDS:.0f} s'}
    if len(samples) < 2:
        return {'up': None, 'reason': 'no IMU samples'}
    size = float(np.median(np.linalg.norm(samples[:, 1:], axis=1)))
    if 0.8 < size < 1.2:
        samples = np.c_[samples[:, 0], samples[:, 1:] * GRAVITY]
    elif not 8.0 < size < 12.0:
        return {'up': None, 'reason': 'the accelerometer reads gravity neither in m/s^2 nor in g'}
    middle = 0.5 * (odometry[0, 0] + odometry[-1, 0])
    try:
        up, bias, covered = _solve(odometry, samples, imu2base)
        halves = max(angle_deg(up, _solve(part, samples, imu2base)[0])
                     for part in (odometry[odometry[:, 0] <= middle],
                                  odometry[odometry[:, 0] >= middle]))
    except ValueError as error:
        return {'up': None, 'reason': str(error)}
    tilt = angle_deg(up, np.array([0., 0., 1.]))
    result = {'up': up.tolist(), 'tilt_deg': round(tilt, 3), 'halves_deg': round(halves, 3),
              'accel_bias': [round(float(b), 3) for b in bias]}
    if covered < MIN_COVERED:
        return {**result, 'up': None, 'reason': f'the IMU covers {covered:.0%} of the session'}
    if tilt > MAX_TILT_DEG:
        return {**result, 'up': None,
                'reason': f'the frame would be {tilt:.0f} degrees off (wrong mounting?)'}
    if np.linalg.norm(bias) > MAX_BIAS:
        return {**result, 'up': None,
                'reason': 'it needs an accelerometer bias no IMU has (wrong mounting or clock?)'}
    if halves >= tilt:
        return {**result, 'up': None,
                'reason': 'the halves of the session differ by more than the frame is tilted'}
    return result


def level(up: np.ndarray, raw: np.ndarray, optimized: np.ndarray) -> np.ndarray:
    """The transform (4 x 4) that makes the map of a session level: the smallest rotation, about
    the origin. ``up`` holds in the frame of the submaps' ``raw`` poses (N x 8, as the odometry),
    the map is where the backend put them (``optimized``, the same submaps)."""
    body = Rotation.from_quat(raw[:, 4:8]).inv().apply(np.asarray(up, dtype=float))
    mean = Rotation.from_quat(optimized[:, 4:8]).apply(body).mean(axis=0)
    mean /= np.linalg.norm(mean)
    axis = np.cross(mean, [0., 0., 1.])
    size = np.linalg.norm(axis)
    transform = np.eye(4)
    if size > 1e-12:
        transform[:3, :3] = Rotation.from_rotvec(
            axis / size * np.arctan2(size, mean[2])).as_matrix()
    return transform


def from_run(out: str | Path, samples: np.ndarray,
             imu2base=None) -> tuple[np.ndarray | None, dict[str, Any]]:
    """The levelling transform of a finished ``live`` run (None: leave it) and a summary."""
    def read(name: str) -> np.ndarray:
        return np.loadtxt(Path(out) / name, comments='#', ndmin=2)
    result = estimate(read('odometry_tum.txt'), samples, imu2base)
    up = result.pop('up')
    if up is None:
        return None, {'levelled': False, **result}
    raw, optimized = read('trajectory_raw.tum'), read('trajectory_optimized.tum')
    if len(raw) != len(optimized) or not len(raw):
        return None, {'levelled': False, **result, 'reason': 'no submap trajectories'}
    transform = level(up, raw, optimized)
    result['tilt_deg'] = round(angle_deg(transform[2, :3], np.array([0., 0., 1.])), 3)
    return transform, {'levelled': True, **result}
