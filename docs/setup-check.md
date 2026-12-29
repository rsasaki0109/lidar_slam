# Check the Sensor Setup from a Recording

```bash
lidarslam-map doctor /path/to/bag --check-setup --params odometry.yaml
python -m lidarslam check-setup /path/to/bag --params odometry.yaml   # the same; also ROS 1 bags
```

![A map that broke because the IMU was mounted upside down, the check that finds it, and the map after changing one line](assets/images/setup_check_demo.webp)

Most maps that come out bent have a cause outside the SLAM: a unit, a clock, a rotation. The check
finds it from the sensor data and names the parameter to set:

```text
Setup check: 1 problem found
  [CLOCK_OFFSET] The LiDAR stamps are 101 ms behind the IMU's (+-4 ms), 2.4 deg in this recording's fast turns.
    Fix: Set lidar_timestamps.offset_seconds: 0.101
```

Without `--params` it assumes no rotation between LiDAR and IMU, and none of the corrections below.

| Code | Found | Set |
|---|---|---|
| `ACCEL_IN_G` | acceleration in g | `imu_acceleration_unit: g` |
| `GYRO_IN_DEG` | gyro in deg/s | scale in the driver |
| `POINT_TIME_UNIT` | point times the odometry would misread (us, ms) | `lidar_timestamps.multiplier_to_seconds` |
| `POINT_TIME_MISSING`, `POINT_TIME_CONSTANT` | no usable time per point | LiDAR driver setting |
| `CLOCK_OFFSET` | LiDAR and IMU clocks apart | `lidar_timestamps.offset_seconds` |
| `IMU_ROTATION` | IMU turned against the extrinsics | `extrinsic_imu2base_quat_xyzw_xyz` |
| `IMU_AXIS_FLIPPED` | a gyro axis with the wrong sign, or two swapped | IMU driver |
| `SENSORS_DISAGREE` | gyro and LiDAR do not see the same rotation | check topics and stamps |

## When a run points here

`python -m lidarslam odometry` and `map`, and so `lidarslam-map start` and `run` with the core engine,
compare the rotation of the finished odometry with the gyro's. When they differ too much, the run ends with

```text
[lidarslam] check: the odometry and the gyro turned differently; the map may be bent. A wrong IMU mounting, clock or axis does that, and so do scans without enough structure
[lidarslam] check: find the cause: python -m lidarslam check-setup /path/to/bag --params map/odometry_params_used.yaml
```

This takes one to two seconds and does not change the map. It says that something is wrong, not what: the
odometry follows a wrong gyro part of the way, so a mounting off by 90 deg can look like 20. Wrong units
(acceleration, gyro, point times) are read off the messages and named at once. The result is also in
`odometry_run_report.json`, under `setup`. The ROS 2 engine and `live` do not have it yet.

It warns when the rotation over four scans differs from the gyro's by more than 3 deg (RMS), or by more than
1 deg and 35 % of the rotation, or when the comparison of `check-setup` finds something.

| First 120 s of | Mistake put in | Runs warned about |
|---|---|---|
| 9 recordings the limits were set on | ten kinds (as below, clock +50 and +100 ms) | 70 / 90; 39 / 47 of those that moved the trajectory by more than 1 m |
| 6 NCLT drives not used before | upside down, 90 deg, 15 deg, clock +100 ms, flipped axis | 6 / 6, 6 / 6, 5 / 6, 5 / 6, 1 / 6 |

Mostly missed are a clock 50 ms off (1 of 9) and a flipped axis (2 of 9). With the right setup none of the
9 and none of the 6 was warned about. A tenth recording was: the odometry failed on it with the settings used. So was a
stretch of the fast MID-360 recording that starts in motion, where the odometry was lost too. The 1 deg
limit was raised from 0.5 after one false warning, on a MID-360 stretch with most scans covered.
Two recordings are too short to compare.

## How it works

It takes the 40 s with the most rotation about several axes, leaving out turns faster than 1 rad/s,
in which scans cannot be registered without an IMU. It registers the scans and compares the rotation
between scans four apart (fewer where registration often fails) with the integrated gyro: their ratio
gives the gyro's unit, the shift at which they agree best the clock offset, the rotation between them
the mounting.
The spread over eight parts of the stretch gives the uncertainty.

## What it does not tell

- Rotation is needed. Without enough of it, the result says `Not determined`: record a few seconds
  with the rig turned about every axis.
- Clock offsets below about 50 ms are reported only when they turn the scans by more than 1.5 deg
  in fast turns, mounting rotations only above 5 deg (more when less certain).
- The translation between LiDAR and IMU is not checked.

## Measured

Known mistakes were put into 12 recordings (Ouster OS0-32, Livox Avia, two MID-360, two short
Livox ones, six NCLT drives with a Velodyne HDL-32E). As recorded, none gave a false alarm; the
five Livox and MID-360 ones were reported as in g, which they are.

| Mistake put in | Found |
|---|---|
| Point times in us / all equal | 12 / 12, 12 / 12 |
| Acceleration in g | 7 / 7 |
| Gyro in deg/s | 11 / 12 |
| Mounting turned by 90 deg / upside down | 11 / 12, 11 / 12 |
| Mounting tilted by 15 deg / 8 deg | 11 / 12, 11 / 12 |
| Clock +100 ms / -100 ms | 11 / 12, 11 / 12 |
| Clock +50 ms / -50 ms (at the reporting limit) | 11 / 12, 3 / 12 |
| Gyro axis flipped | 11 / 12 |

One recording (9 s) is too short to compare the sensors; it accounts for one miss in each row that needs that.
Thresholds were set on the NCLT drives and the two short recordings. The Ouster, Avia and first
MID-360 recordings were then run blind: no false alarm, 31 of 37 mistakes found; five of the six misses were mounting
rotations and a flipped axis of the slow MID-360 one, after which the uncertainty at which a rotation
is still reported was raised from 1 to 5 deg. The second MID-360 recording was first run with it. NCLT's clocks measure 19-26 ms apart on all six drives; correcting
that did not change the odometry's error consistently, so it is not reported.

The table is with a later change, made on the same recordings: poses four scans apart are compared
instead of neighbours (their registration error is the same, the rotation is larger), and fast turns do
not count when the 40 s are chosen. Before it, 124 of the 151 mistakes were found, now 133. On 15 more
40 s stretches of the two MID-360 recordings, cut without regard to how much they turn, it is 152 of 180
instead of 117, and 3 false alarms (`SENSORS_DISAGREE`) are gone; small tilts (8 deg: 6 of 15) and a
flipped axis (9 of 15) are still often missed there. On eight NCLT drives not used before, nothing
changed: all mistakes but the -50 ms clock were found. One of them (`2012-11-16`) was reported as recorded, before
and after: its LiDAR stamps are 312 ms (+-1) behind.
Seven pairs of a LiDAR with the gyro of another recording were all told apart.

What a mistake costs, and what setting what the check says gives back (RKO-LIO odometry, trajectory
RMSE against ground truth, a fast handheld MID-360 recording of 223 s, `outdoor_hard_02b` of the
[AIST localization dataset](https://zenodo.org/records/10122133)):

| Mistake | With it | As the check says |
|---|---|---|
| none | 0.33 m | |
| acceleration in g (as this sensor records it) | 1.84 m | 0.33 m |
| point times in us | 1.50 m | 0.34 m |
| clock 50 ms / 100 ms | 0.93 m / 3.76 m | 0.31 m / 0.31 m |
| mounting tilted by 15 deg | 2.15 m | 0.31 m |
| mounting turned by 90 deg | 11.8 m | 0.33 m |
| mounting upside down | 33.0 m | 0.33 m |
| gyro in deg/s | 45.6 m | (scale in the driver) |

It matters most in fast motion. On the slow OS0-32 recording only the gyro unit broke the odometry (8.5 m); the
other mistakes left it at 2-6 cm against 2 cm. On the Livox Avia recording the odometry is off by 2-3 m with a
correct setup too, so no setting repairs it.
