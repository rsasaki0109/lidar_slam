"""After a run: does the sensor setup look wrong, so that ``check-setup`` is worth running?

A wrong mounting, clock or unit bends the map without stopping the odometry. This compares the
rotation of the finished odometry with the gyro's, as the parameters place it, over the 120 s with
the most rotation. It needs no further registration, only what passed through the odometry.

It says *that* something is wrong, not what: the odometry follows a wrong gyro part of the way, so
a mounting off by 90 deg can look like 20 deg. ``python -m lidarslam check-setup`` registers the
scans without the IMU and names the cause. Units are the exception, they are read off the messages.
"""

from __future__ import annotations

import math
import shlex
from array import array
from pathlib import Path
from typing import Any

import numpy as np
import yaml
from scipy.spatial.transform import Rotation

from lidarslam import setup_check

WINDOW_S = 120.0
STEP = 4  # odometry outputs between the poses compared, as setup_check
MIN_OUTPUTS = 60
# Where the odometry held, right setups measured at most 1.7 deg; the share passed 0.23 only at 0.5 deg
# (docs/setup-check.md).
MAX_MISMATCH_SHARE = 0.35  # of the rotation
MIN_MISMATCH_DEG = 1.0  # below it a large share only says that there was little rotation
MAX_MISMATCH_DEG = 3.0
UNIT_CODES = {'ACCEL_IN_G', 'ACCEL_NOT_IN_G', 'POINT_TIME_UNIT'}
TIMED_SCANS = 30
PARAMS_FILE = 'odometry_params_used.yaml'


class Monitor:
    """Collects what the check needs while the odometry runs."""

    def __init__(self, params: dict[str, Any]):
        self.params = dict(params)
        self.packets = False  # Velodyne packets, which check-setup does not read
        self._imu = array('d')
        self._poses = array('d')
        self._scans: list[setup_check.Scan] = []
        self._origin: int | None = None

    def _seconds(self, header: Any) -> float:
        sec = int(header.stamp.sec)
        if self._origin is None:
            self._origin = sec
        return (sec - self._origin) + int(header.stamp.nanosec) * 1e-9

    def add_imu(self, message: Any) -> None:
        self._imu.extend((self._seconds(message.header), *message.angular_velocity, *message.linear_acceleration))

    def add_lidar(self, message: Any) -> None:
        self._seconds(message.header)
        if len(self._scans) < TIMED_SCANS:
            scan = setup_check._scan(message, self._origin, 500)
            if scan is not None and (not self._scans or scan.stamp > self._scans[-1].stamp):
                self._scans.append(scan)

    def add_output(self, output: dict[str, Any]) -> None:
        seconds, nanoseconds = divmod(int(output['time_ns']), 10**9)
        self._poses.extend(((seconds - (self._origin or 0)) + nanoseconds * 1e-9, *output['pose'][3:7]))

    def result(self) -> dict[str, Any]:
        """``suspect``, the unit ``findings`` and the mismatch of odometry and gyro."""
        imu = np.array(self._imu).reshape(-1, 7)
        poses = np.array(self._poses).reshape(-1, 5)
        imu = imu[np.r_[True, np.diff(imu[:, 0]) > 0]] if len(imu) else imu
        return assess(setup_check.Imu(imu[:, 0], imu[:, 1:4], imu[:, 4:7]), poses[:, 0], poses[:, 1:5],
                      self._scans, self.params)


def _unit_findings(imu: setup_check.Imu, scans: list[setup_check.Scan], params: dict[str, Any]) -> list[dict[str, str]]:
    force = float(np.median(np.linalg.norm(imu.accel, axis=1)))
    result: dict[str, Any] = {'accel_median': force, 'accel_unit': (
        'm/s^2' if 8.0 < force < 12.0 else 'g' if 0.8 < force < 1.2 else 'unknown')}
    if len(scans) > 1:
        result['point_times'] = setup_check.check_point_times(scans)
    return [f for f in setup_check.findings(result, params=params) if f['code'] in UNIT_CODES]


def assess(imu: setup_check.Imu, times: np.ndarray, quaternions: np.ndarray, scans: list[setup_check.Scan],
           params: dict[str, Any]) -> dict[str, Any]:
    """The check on arrays: odometry ``times`` (s, clock of ``imu``) and ``quaternions`` (x, y, z, w)."""
    if len(imu.times) < 100:
        return {'suspect': False, 'status': 'too_short', 'findings': []}
    found = _unit_findings(imu, scans, params)
    # deg/s in a rad/s field: 10 rad/s is a spin no mapping run keeps up for 5 % of its time.
    if np.percentile(np.linalg.norm(imu.gyro, axis=1), 95) > 10.0:
        found.append({'code': 'GYRO_IN_DEG', 'message': 'The gyro reads more than 10 rad/s: it is probably in deg/s.',
                      'fix': 'Multiply angular_velocity by 0.0174533.'})
    result: dict[str, Any] = {'suspect': bool(found), 'status': 'too_short', 'findings': found}
    begin, end = setup_check.choose_window(imu, WINDOW_S)
    inside = (times >= begin) & (times <= end)
    times, quaternions = times[inside], quaternions[inside]
    if len(times) < MIN_OUTPUTS:
        return result
    part = (imu.times > times[0] - 1.0) & (imu.times < times[-1] + 1.0)
    if part.sum() < 100:
        return result
    imu = setup_check.Imu(imu.times[part], imu.gyro[part], imu.accel[part])
    extrinsic = params.get('extrinsic_imu2base_quat_xyzw_xyz')
    mount = (Rotation.from_quat([float(v) for v in extrinsic[:4]]) if extrinsic else Rotation.identity()).as_matrix()

    poses = np.tile(np.eye(4), (len(times), 1, 1))
    rotations = Rotation.from_quat(quaternions)
    poses[:, :3, :3] = rotations.as_matrix()
    compared = setup_check.compare(times, poses, np.ones(len(times)), imu)
    result['status'] = compared['status']
    if compared['status'] not in ('measured', 'mirrored', 'disagree'):
        return result
    turned = (rotations[:-STEP].inv() * rotations[STEP:]).as_rotvec()
    gyro = setup_check._Gyro(imu.times, imu.gyro).steps(times[:-STEP], times[STEP:]) @ mount.T
    whole = times[STEP:] - times[:-STEP] < 2.5 * STEP * np.median(np.diff(times))
    mismatch = float(np.sqrt(np.mean(np.sum((turned - gyro)[whole] ** 2, axis=1))))
    share = mismatch / max(float(np.sqrt(np.mean(np.sum(gyro[whole] ** 2, axis=1)))), 1e-9)
    degrees = math.degrees(mismatch)
    units = {'accel_unit': 'm/s^2', 'accel_median': setup_check.GRAVITY}  # judged above
    disagree = bool(setup_check.findings({**compared, **units}, mount))
    result.update(mismatch_deg=degrees, mismatch_share=share)
    result['suspect'] = bool(found or disagree or degrees > MAX_MISMATCH_DEG or (
        share > MAX_MISMATCH_SHARE and degrees > MIN_MISMATCH_DEG))
    return result


def report(monitor: Monitor, log_path: str | Path, out: Path) -> tuple[dict[str, Any], list[str]]:
    """The result and its lines for the user; a suspect run also gets its parameters in ``out``.

    A failure of the check is reported in the result: it must not cost a finished map.
    """
    try:
        result = monitor.result()
    except Exception as exc:  # noqa: B902
        return {'suspect': False, 'status': f'failed: {exc}', 'findings': []}, []
    if not result['suspect']:
        return result, []
    lines = [f'{f["message"]} {f["fix"]}' for f in result['findings']]
    if not lines:
        lines = ['the odometry and the gyro turned differently; the map may be bent. A wrong IMU mounting, clock or '
                 'axis does that, and so do scans without enough structure']
    if not monitor.packets:
        (out / PARAMS_FILE).write_text(yaml.safe_dump(monitor.params, sort_keys=True), encoding='utf-8')
        result.update(log=str(Path(log_path).resolve()), params_file=PARAMS_FILE)
    return result, lines


def command(result: dict[str, Any], out: Path) -> str | None:
    """What to run to find the cause; built when shown, as ``lidarslam-map`` renames ``out`` at the end."""
    if 'log' not in result:
        return None
    return (f'python -m lidarslam check-setup {shlex.quote(result["log"])} '
            f'--params {shlex.quote(str(out / result["params_file"]))}')
