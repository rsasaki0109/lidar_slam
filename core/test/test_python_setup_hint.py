"""lidarslam.setup_hint: a run whose sensor setup looks wrong points to check-setup."""

import json
import shlex
from types import SimpleNamespace

import numpy as np
import pytest
import yaml
from lidarslam import setup_check, setup_hint
from scipy.spatial.transform import Rotation

UPSIDE_DOWN = Rotation.from_euler('x', 180, degrees=True)


def attitude(times):
    return Rotation.from_euler('zyx', np.stack([0.8 * np.sin(1.1 * times), 0.3 * np.sin(1.9 * times),
                                                0.25 * np.sin(2.3 * times + 1)], 1))


def imu_of(mount=None, scale=1.0, gravity=9.81):
    """The IMU of a rig with :func:`attitude`, mounted ``mount`` (IMU to base)."""
    mount = mount or Rotation.identity()
    times = np.arange(-1.0, 41.0, 0.005)
    rate = (attitude(times - 1e-3).inv() * attitude(times + 1e-3)).as_rotvec() / 2e-3
    up = attitude(times).inv().apply([0, 0, gravity])
    return setup_check.Imu(times, mount.inv().apply(rate) * scale, mount.inv().apply(up))


def odometry(noise_deg=0.1):
    times = np.arange(0.0, 40.0, 0.1)
    noise = Rotation.from_rotvec(np.random.default_rng(1).normal(0, np.radians(noise_deg), (len(times), 3)))
    return times, (attitude(times) * noise).as_quat()


def params_of(mount=None, **more):
    quaternion = (mount or Rotation.identity()).as_quat()
    return {'extrinsic_imu2base_quat_xyzw_xyz': [*map(float, quaternion), 0, 0, 0], **more}


def codes(result):
    return [item['code'] for item in result['findings']]


@pytest.mark.parametrize('mount', [None, UPSIDE_DOWN])
def test_a_right_setup_is_not_suspect(mount):
    result = setup_hint.assess(imu_of(mount), *odometry(), [], params_of(mount))
    assert not result['suspect']
    assert result['status'] == 'measured'
    assert result['mismatch_share'] < 0.1


@pytest.mark.parametrize('mount', [UPSIDE_DOWN, Rotation.from_euler('z', 90, degrees=True),
                                   Rotation.from_euler('y', 15, degrees=True)])
def test_a_wrong_mounting_is_suspect_without_a_named_cause(mount):
    result = setup_hint.assess(imu_of(mount), *odometry(), [], params_of())
    assert result['suspect']
    assert codes(result) == []


def test_units_are_named():
    result = setup_hint.assess(imu_of(gravity=1.0), *odometry(), [], params_of())
    assert result['suspect'] and codes(result) == ['ACCEL_IN_G']
    known = params_of(imu_acceleration_unit='g')
    assert not setup_hint.assess(imu_of(gravity=1.0), *odometry(), [], known)['suspect']
    assert 'GYRO_IN_DEG' in codes(setup_hint.assess(imu_of(scale=180 / np.pi), *odometry(), [], params_of()))
    scans = [setup_check.Scan(0.1 * k, np.zeros((5, 3)), np.linspace(0, 99_000, 5)) for k in range(20)]
    result = setup_hint.assess(imu_of(), *odometry(), scans, params_of())  # us, which would be read as ns
    assert result['suspect'] and codes(result) == ['POINT_TIME_UNIT']


def test_nothing_is_said_about_little_data_or_rotation():
    times, quaternions = odometry()
    assert not setup_hint.assess(imu_of(UPSIDE_DOWN), times[:40], quaternions[:40], [], params_of())['suspect']
    still = np.tile([0.0, 0.0, 0.0, 1.0], (len(times), 1))
    imu = imu_of()
    imu.gyro[:] = 0.0
    result = setup_hint.assess(imu, times, still, [], params_of())
    assert not result['suspect'] and result['status'] == 'no_rotation'


def feed(monitor, imu, times, quaternions):
    def message(seconds, **fields):
        nanoseconds = round((seconds + 1000) * 1e9)
        stamp = SimpleNamespace(sec=nanoseconds // 10**9, nanosec=nanoseconds % 10**9)
        return SimpleNamespace(header=SimpleNamespace(stamp=stamp), **fields)
    for row in zip(imu.times, imu.gyro, imu.accel):
        monitor.add_imu(message(row[0], angular_velocity=list(row[1]), linear_acceleration=list(row[2])))
    for seconds, quaternion in zip(times, quaternions):
        monitor.add_output({'time_ns': round((seconds + 1000) * 1e9), 'pose': [0.0, 0.0, 0.0, *quaternion]})


def test_the_report_gives_the_command_and_the_parameters_used(tmp_path):
    monitor = setup_hint.Monitor(params_of(lidar_topic='/points', imu_topic='/imu'))
    feed(monitor, imu_of(UPSIDE_DOWN), *odometry())
    result, lines = setup_hint.report(monitor, tmp_path / 'my bag', tmp_path)
    assert result['suspect'] and len(lines) == 1
    json.dumps(result)
    assert yaml.safe_load((tmp_path / setup_hint.PARAMS_FILE).read_text()) == monitor.params
    renamed = tmp_path / 'final'  # as lidarslam-map does after the run
    words = shlex.split(setup_hint.command(result, renamed))
    assert words == ['python', '-m', 'lidarslam', 'check-setup', str(tmp_path / 'my bag'),
                     '--params', str(renamed / setup_hint.PARAMS_FILE)]


def test_a_right_run_leaves_no_file_and_a_failing_check_no_error(tmp_path, monkeypatch):
    monitor = setup_hint.Monitor(params_of())
    feed(monitor, imu_of(), *odometry())
    result, lines = setup_hint.report(monitor, tmp_path / 'bag', tmp_path)
    assert not result['suspect'] and lines == [] and list(tmp_path.iterdir()) == []
    assert setup_hint.command(result, tmp_path) is None
    monkeypatch.setattr(setup_hint, 'assess', lambda *_: 1 / 0)
    result, lines = setup_hint.report(monitor, tmp_path / 'bag', tmp_path)
    assert not result['suspect'] and result['status'].startswith('failed') and lines == []
