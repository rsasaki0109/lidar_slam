"""lidarslam.setup_check: units, clock offset and mounting rotation from a recording."""

import numpy as np
import pytest
from lidarslam import setup_check as check
from scipy.spatial.transform import Rotation

MOUNT = Rotation.from_euler('xyz', [180, 0, 90], degrees=True).as_matrix()  # IMU to LiDAR


def attitude(times, planar=False):
    """A rig waved about by hand, or one that turns about z only."""
    yaw = 0.8 * np.sin(1.1 * times) + 0.3 * np.sin(2.7 * times)
    if planar:
        return Rotation.from_euler('z', yaw[:, None])
    return Rotation.from_euler('zyx', np.stack([yaw, 0.3 * np.sin(1.9 * times), 0.25 * np.sin(2.3 * times + 1)], 1))


def imu_of(planar=False, shift=0.0, length=22.0):
    """The IMU of a rig whose LiDAR has :func:`attitude`; its stamps run ``shift`` late."""
    times = np.arange(-1.0, length, 0.005)
    rate = (attitude(times - 1e-3, planar).inv() * attitude(times + 1e-3, planar)).as_rotvec() / 2e-3
    up = attitude(times, planar).inv().apply([0, 0, 9.81])
    return check.Imu(times + shift, rate @ MOUNT, up @ MOUNT)


def motion_of(planar=False):
    times = np.arange(0.0, 20.0, 0.1)
    poses = np.tile(np.eye(4), (len(times), 1, 1))
    noise = Rotation.from_rotvec(np.random.default_rng(1).normal(0, 1e-3, (len(times), 3)))
    poses[:, :3, :3] = (attitude(times, planar) * noise).as_matrix()
    return times, poses, np.ones(len(times))


def result_of(imu, planar=False):
    return {'accel_unit': 'm/s^2', 'accel_median': 9.81, 'point_times': {'status': 'ok'},
            **check.compare(*motion_of(planar), imu)}


def codes(result, configured=MOUNT):
    return [item['code'] for item in check.findings(result, configured)]


def test_a_correct_setup_has_no_findings():
    result = result_of(imu_of())
    assert codes(result) == []
    assert check.undetermined(result) == []
    assert result['gyro_unit'] == 'rad/s'
    turned = Rotation.from_matrix(np.asarray(result['rotation_imu_to_lidar']) @ MOUNT.T).magnitude()
    assert np.degrees(turned) < 0.5


@pytest.mark.parametrize('shift', [0.08, -0.08])
def test_clock_offset_and_the_value_to_set(shift):
    result = result_of(imu_of(shift=shift))
    assert result['clock_offset_s'] == pytest.approx(shift, abs=0.003)
    found = check.findings(result, MOUNT)
    assert [item['code'] for item in found] == ['CLOCK_OFFSET']
    value = float(found[0]['fix'].split('offset_seconds:')[1])
    assert value == pytest.approx(shift, abs=0.003)


def test_mounting_rotation_is_suggested_in_right_angles():
    result = result_of(imu_of())
    found = check.findings(result)  # no extrinsics given
    assert [item['code'] for item in found] == ['IMU_ROTATION']
    quaternion = np.array([float(v) for v in found[0]['fix'].split('[')[1].rstrip(']').split(',')])
    assert Rotation.from_quat(quaternion).as_matrix() == pytest.approx(MOUNT, abs=1e-3)


def test_gyro_in_degrees():
    imu = imu_of()
    assert codes(result_of(check.Imu(imu.times, np.degrees(imu.gyro), imu.accel))) == ['GYRO_IN_DEG']


def test_a_flipped_axis_is_not_taken_for_a_mounting():
    imu = imu_of()
    assert codes(result_of(check.Imu(imu.times, imu.gyro * [1, -1, 1], imu.accel))) == ['IMU_AXIS_FLIPPED']


def test_gyro_of_another_recording_disagrees():
    imu = imu_of()
    assert codes(result_of(check.Imu(imu.times, imu.gyro[::-1].copy(), imu.accel))) == ['SENSORS_DISAGREE']


def test_turning_about_one_axis_leaves_the_rotation_open():
    result = result_of(imu_of(planar=True), planar=True)
    assert 'mounting rotation' in check.undetermined(result)
    assert codes(result) == []
    # The heading of the mounting cannot be told, upside down can.
    heading = Rotation.from_euler('z', 90, degrees=True).as_matrix() @ MOUNT
    assert codes(result, heading) == []
    assert codes(result, np.diag([1.0, -1.0, -1.0]) @ MOUNT) == ['IMU_ROTATION']


def test_a_rotation_good_enough_to_report_is_not_called_undetermined():
    result = {**result_of(imu_of()), 'accel_unit': 'm/s^2', 'accel_median': 9.81}
    result['rotation_sigma_deg'] = [0.4, 0.9, 2.4]
    found = check.findings(result, np.diag([1.0, -1.0, -1.0]) @ MOUNT)
    assert [item['code'] for item in found] == ['IMU_ROTATION']
    text = check.describe(result, found)
    assert 'mounting rotation known to 2.4 deg' in text
    assert 'Not determined' not in text


def test_standing_still_measures_nothing():
    times, poses, quality = motion_of()
    poses[:] = np.eye(4)
    imu = imu_of()
    result = {'accel_unit': 'm/s^2', 'accel_median': 9.81, 'point_times': {'status': 'ok'},
              **check.compare(times, poses, quality, imu)}
    assert result['status'] == 'no_rotation'
    assert codes(result) == []
    assert check.undetermined(result)


def scans_of(raw):
    return [check.Scan(0.1 * i, np.zeros((5, 3)), None if raw is None else np.asarray(raw, float)) for i in range(60)]


@pytest.mark.parametrize('scale, unit, status', [
    (1.0, 's', 'ok'), (1e9, 'ns', 'ok'), (1e6, 'us', 'misread')])
def test_point_time_units(scale, unit, status):
    result = check.check_point_times(scans_of(np.linspace(0, 0.099, 5) * scale))
    assert (result['unit'], result['status']) == (unit, status)
    assert result['span_s'] == pytest.approx(0.099)


def test_point_times_missing_or_constant():
    assert check.check_point_times(scans_of(None))['status'] == 'missing'
    assert check.check_point_times(scans_of(np.zeros(5)))['status'] == 'constant'


def test_slow_motion_under_registration_noise():
    """Half a degree of error per pose, as measured on a MID-360: more than the turn of one scan."""
    times, poses, quality = motion_of()
    slow = attitude(0.3 * times)
    noise = Rotation.from_rotvec(np.random.default_rng(3).normal(0, np.radians(0.3), (len(times), 3)))
    poses[:, :3, :3] = (slow * noise).as_matrix()
    imu_times = np.arange(-1.0, 22.0, 0.005)
    rate = (attitude(0.3 * (imu_times - 1e-3)).inv() * attitude(0.3 * (imu_times + 1e-3))).as_rotvec() / 2e-3
    imu = check.Imu(imu_times, rate @ MOUNT, np.tile([0, 0, 9.81], (len(imu_times), 1)))
    result = {'accel_unit': 'm/s^2', 'accel_median': 9.81, 'point_times': {'status': 'ok'},
              **check.compare(times, poses, quality, imu)}
    assert result['status'] == 'measured'
    assert result['interval_scans'] == 4
    assert codes(result) == []


def test_few_connected_scans_are_compared_over_shorter_spans():
    times, poses, quality = motion_of()
    quality[::4] = 0.0  # never four scans in a row
    result = check.compare(times, poses, quality, imu_of())
    assert result['interval_scans'] == 2
    assert result['status'] == 'measured'


@pytest.mark.parametrize('unit', [1.0, 180 / np.pi])
def test_the_window_avoids_turns_too_fast_to_register(unit):
    times = np.arange(0.0, 200.0, 0.01)
    turn = np.stack([np.sin(1.1 * times), np.sin(1.7 * times), np.sin(2.3 * times)], 1)
    gyro = turn * np.where(times < 100, 3.0, np.where(times < 150, 0.4, 0.05))[:, None]
    begin, end = check.choose_window(check.Imu(times, gyro * unit, np.zeros_like(gyro)), 40.0)
    assert begin >= 100 and end <= 150


def test_scans_of_a_room_registered_without_an_imu():
    """From points to the finding: a spinning LiDAR waved in a room, its IMU in g."""
    random = np.random.default_rng(2)
    scans = []
    for start in np.arange(0.0, 7.0, 0.1):
        offsets = np.sort(random.uniform(0, 0.1, 3000))
        turn = attitude(start + offsets)
        azimuth, height = 2 * np.pi * offsets / 0.1, random.uniform(-0.7, 0.7, 3000)
        rays = np.stack([np.cos(azimuth) * np.cos(height), np.sin(azimuth) * np.cos(height), np.sin(height)], 1)
        world = turn.apply(rays)
        with np.errstate(divide='ignore'):
            reach = np.where(world > 0, np.array([4.0, 6.0, 2.0]) / world, np.array([-5.0, -3.0, -1.2]) / world)
        scans.append(check.Scan(start, rays * reach.min(axis=1)[:, None], offsets * 1e9))
    imu = imu_of(length=8.5)
    result = check.measure_data(check.Imu(imu.times, imu.gyro, imu.accel / 9.80665), 0, scans)
    assert codes(result) == ['ACCEL_IN_G']
    assert result['agreement'] > 0.98
    assert abs(result['clock_offset_s']) < 0.004


def test_configured_rotation_from_parameters():
    params = {'extrinsic_imu2base_quat_xyzw_xyz': [*Rotation.from_matrix(MOUNT).as_quat(), 0, 0, 0],
              'extrinsic_lidar2base_quat_xyzw_xyz': [0, 0, 0, 1, 0, 0, 0]}
    assert check.configured_rotation(params) == pytest.approx(MOUNT)
    assert check.configured_rotation({}) is None


def test_what_the_parameters_already_correct_is_no_finding():
    result = result_of(imu_of(shift=0.08))
    result['accel_unit'] = 'g'
    result['point_times'] = check.check_point_times(scans_of(np.linspace(0, 0.099, 5) * 1e6))
    assert codes(result) == ['ACCEL_IN_G', 'POINT_TIME_UNIT', 'CLOCK_OFFSET']
    params = {'imu_acceleration_unit': 'g', 'lidar_timestamps.multiplier_to_seconds': 1e-6,
              'lidar_timestamps.offset_seconds': 0.08}
    assert check.findings(result, MOUNT, params) == []
    params = {'imu_acceleration_unit': 'g', 'lidar_timestamps.multiplier_to_seconds': 1e-9,
              'lidar_timestamps.offset_seconds': -0.08}
    assert [item['code'] for item in check.findings(result, MOUNT, params)] == ['POINT_TIME_UNIT', 'CLOCK_OFFSET']
    result['accel_unit'] = 'm/s^2'
    assert check.findings(result, MOUNT, {'imu_acceleration_unit': 'g'})[0]['code'] == 'ACCEL_NOT_IN_G'
