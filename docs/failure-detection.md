# Runtime failure detection

`slam_health_monitor_node` (package `graph_based_slam`) watches a running SLAM
system and reports on `/diagnostics` (`diagnostic_msgs/DiagnosticArray`) when
a sensor stops, a scan is blocked, the IMU freezes, or the odometry diverges.
It only observes: it never changes the SLAM pipeline, so it can run next to
any frontend (RKO-LIO, scanmatcher, small_gicp odometry) and backend.

The degeneracy tools ([Degeneracy Resilience Guide](degeneracy-guide.md)) say
*where geometry is weak*; this monitor says *that something has gone wrong
now*, in the standard ROS diagnostics format that `rqt_runtime_monitor`,
`diagnostic_aggregator` and Autoware's system monitor already read.

## Running it

Next to live sensors (all three inputs; the IMU also enables the
odometry/gyro cross-check):

```bash
ros2 launch graph_based_slam slam_health_monitor.launch.py \
  lidar_topic:=/livox/lidar imu_topic:=/livox/imu odom_topic:=/rko_lio/odometry
ros2 topic echo /diagnostics
```

With the RKO-LIO + graph SLAM launch (watches `/rko_lio/frame` and
`/rko_lio/odometry`; the offline node reads the bag itself, so the raw IMU is
not on a topic there):

```bash
ros2 launch lidarslam rko_lio_slam.launch.py bag_path:=... use_health_monitor:=true
```

An empty topic turns that input off. Thresholds are in
[`graph_based_slam/param/slam_health_monitor.yaml`](https://github.com/rsasaki0109/lidar_slam/blob/main/graph_based_slam/param/slam_health_monitor.yaml);
a threshold of 0 turns that check off.

## Output

One `DiagnosticStatus` per check, named `slam_health_monitor: <check>`, plus
`slam_health_monitor: summary` with the worst level. Every anomaly has a
stable reason code (`HEALTH_*`) in the message, and its count over the run is
in the status values (`events.HEALTH_...`). An event keeps its check raised
for `event_hold_sec` (5 s), so a single-scan jump is not lost between two
publications. Each level change is also logged once (ERROR/WARN, and
"OK again"), and the node logs the event totals of the run when it exits, so
an offline or unattended run keeps a record.

| Check | Reason code | Level | Condition (default) |
| --- | --- | --- | --- |
| `*_stream` | `HEALTH_STREAM_TIMEOUT` | ERROR | No message for `timeout_sec` (LiDAR 1.0 s, IMU 0.5 s, odometry 1.0 s) |
| `*_stream` | `HEALTH_STREAM_LOW_RATE` | WARN | Receive rate over 2 s below `min_rate_hz` (LiDAR 5, IMU 50, odometry 5) |
| `*_stream` | `HEALTH_STAMP_NONMONOTONIC` | ERROR | Header stamp went backwards |
| `*_stream` | `HEALTH_STAMP_DUPLICATE` | WARN | Same header stamp twice |
| `*_stream` | `HEALTH_STAMP_GAP` | WARN | Stamp step above `gap_factor` x the median step (dropped messages) |
| `*_stream` | `HEALTH_STREAM_LATENCY` | WARN | Receive time - stamp above `max_latency_sec` (off by default: playback without sim time has any offset) |
| `lidar_scan` | `HEALTH_SCAN_TOO_FEW_POINTS` | ERROR | Fewer than `min_valid_points` (100) finite, non-zero points |
| `lidar_scan` | `HEALTH_SCAN_POINT_DROP` | WARN | Valid points below `point_drop_ratio` (0.3) x the median of the last 50 scans |
| `lidar_scan` | `HEALTH_SCAN_BLOCKAGE` | WARN / ERROR | Share of returns closer than `near_range` (0.5 m) at least 0.3 / 0.7 |
| `lidar_scan` | `HEALTH_SCAN_UNREADABLE` | ERROR | No FLOAT32 x/y/z fields, or truncated data |
| `imu_data` | `HEALTH_IMU_NONFINITE` | ERROR | NaN or Inf in the reading |
| `imu_data` | `HEALTH_IMU_FROZEN` | ERROR | `frozen_samples` (50) bit-identical consecutive readings (stuck driver) |
| `imu_data` | `HEALTH_IMU_SATURATION` | WARN | A component at `accel_saturation` / `gyro_saturation` (off by default; driver units) |
| `odometry` | `HEALTH_ODOM_NONFINITE` | ERROR | NaN/Inf pose or zero quaternion |
| `odometry` | `HEALTH_ODOM_QUATERNION_NORM` | WARN | Quaternion norm off 1 by more than 0.01 |
| `odometry` | `HEALTH_ODOM_SPEED_LIMIT` | ERROR | Implied speed above `max_linear_speed` (30 m/s) |
| `odometry` | `HEALTH_ODOM_ACCEL_JUMP` | WARN | Implied acceleration above `max_linear_accel` (50 m/s²) |
| `odometry` | `HEALTH_ODOM_ANGULAR_RATE` | ERROR | Implied angular rate above `max_angular_rate` (10 rad/s) |
| `odometry` | `HEALTH_ODOM_COVARIANCE` | WARN / ERROR | `3 x sqrt(largest x-y covariance eigenvalue)` at least 1.2 / 1.5 m (skipped when the covariance is all zero) |
| `odometry` | `HEALTH_ODOM_IMU_ROTATION_MISMATCH` | WARN / ERROR | Odometry and gyro rotation differ by at least 0.17 / 0.35 rad summed over 1 s |

## Where the checks come from

| Check | Source |
| --- | --- |
| Stream timeout and minimum rate | Autoware [`topic_state_monitor`](https://github.com/autowarefoundation/autoware.universe/tree/main/system/topic_state_monitor) |
| Near-return blockage, point drop | Autoware [`blockage_diag`](https://github.com/autowarefoundation/autoware.universe/tree/main/sensing/autoware_pointcloud_preprocessor) (share of no-return / blocked pixels) |
| Odometry speed limit | LIO-SAM `imuPreintegration.cpp` `failureDetection()` (velocity above 30 m/s resets the estimator) |
| Odometry against dead reckoning | Autoware [`pose_instability_detector`](https://github.com/autowarefoundation/autoware.universe/tree/main/localization/autoware_pose_instability_detector) |
| Pose covariance error ellipse | Autoware [`localization_error_monitor`](https://github.com/autowarefoundation/autoware.universe/tree/main/localization/autoware_localization_error_monitor) (scale 3, warn 1.2 m, error 1.5 m) |

### Odometry/gyro cross-check

A registration failure in a LiDAR(-inertial) odometry usually shows first as
a rotation that the IMU did not measure. For each odometry step the monitor
integrates the gyro over the same stamp interval (trapezoidal, refusing gaps
longer than 0.1 s) and compares the two rotation **angles**. The angle of a
relative rotation does not change under a fixed change of frame
(`angle(A R Aᵀ) = angle(R)`), so the check needs no IMU-to-base extrinsic and
no calibration. It needs the IMU and odometry stamps on one clock: intervals
the IMU buffer does not cover are skipped and counted
(`imu_uncovered_steps`), never compared. A tightly coupled LIO uses the same
IMU, so on a LIO this cross-check mostly catches gross failures (map-matching
jumps); on a LiDAR-only odometry it is an independent sensor.

## Limits

- Detection only. Acting on it (dropping keyframes, restarting the frontend,
  relocalizing) is up to the integration, e.g. a node that reads the summary
  level.
- The blockage check counts near returns. On a deskewed or range-cropped
  cloud (such as `/rko_lio/frame`, which drops points under `min_range`)
  only the point count checks apply; point the monitor at the raw driver
  topic to check for blockage.
- Rates are measured on receive time, so offline playback faster than real
  time never reads as too slow, and the end of a bag reads as a timeout.

The checks are pure functions in
`graph_based_slam/include/graph_based_slam/slam_health_monitor.hpp`, covered
by `graph_based_slam/test/test_slam_health_monitor.cpp`.
