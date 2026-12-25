# Runtime failure detection

`slam_health_monitor_node` (package `graph_based_slam`) watches a running SLAM
system and reports on `/diagnostics` (`diagnostic_msgs/DiagnosticArray`) when
a sensor stops, a scan is blocked, the IMU freezes, the odometry diverges, or a
moving object starts to pull the scan matching.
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

There it also watches `/rko_lio/sector_consistency`, and `use_health_monitor:=true` turns on
RKO-LIO's `point_to_plane_diagnostics`, which publishes it (unless
`point_to_plane_diagnostics:=false`). The diagnostics leave the poses unchanged and make ICP
about a quarter to two fifths slower.

An empty topic turns that input off. Thresholds are in
[`ros/graph_based_slam/param/slam_health_monitor.yaml`](https://github.com/rsasaki0109/lidar_slam/blob/develop/ros/graph_based_slam/param/slam_health_monitor.yaml);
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
| `sector_consistency` | `HEALTH_SECTOR_DISAGREEMENT` | WARN (ERROR off) | Median over 1 s of the scan sectors' disagreement at least `sector.warn_m` (0.12 m); see [Moving objects](#moving-objects-sector-consistency) |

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

### Moving objects: sector consistency

[![Real HILTI exp07 walk: the camera follows the sensor into the corridor, the health panel turns from OK to DEGENERATE, the screen glows red and "Degeneracy detected" appears, then the title "Failure detection on real rosbags"](assets/images/real_data_failure_detection_open.gif)](https://github.com/rsasaki0109/lidar_slam_ros2/blob/develop/ros/lidarslam/images/real_data_failure_detection.mp4)

The real-recording checks in one 41 s video
([MP4](https://github.com/rsasaki0109/lidar_slam_ros2/blob/develop/ros/lidarslam/images/real_data_failure_detection.mp4)):
the translation observability check firing as the HILTI exp07 walk enters the corridor, the whole
walk with the corridor axis flagged, the 13 min UrbanNav-HK drive with the moving-object check at
0 warnings, and a Hong Kong junction stop with traffic beside the car
([how it is made](readme-media.md#failure-detection-on-real-rosbags-roslidarslamimagesreal_data_failure_detectionmp4)).

![A simulated truck comes up beside the robot: plain RKO-LIO slips 3.5 m with it, the sector consistency check warns as it closes in, and with the sector left out the odometry stays within 0.5 m](assets/images/truck_failure_demo.gif)

The truck scenario, plain RKO-LIO against `sector_reject_disagreement: 0.12`
([MP4](https://github.com/rsasaki0109/lidar_slam_ros2/blob/develop/ros/lidarslam/images/truck_failure_demo.mp4);
how it is made: [README media](readme-media.md#a-truck-beside-the-robot-docsassetsimagestruck_failure_demogif)).

A large vehicle beside the robot can drag a LiDAR odometry along with it: in
[simulation](research/truck-alongside-simulation-2026-12.md) a truck that comes up from behind
and keeps pace costs RKO-LIO 3.5 m of an 86 m drive, and one that overtakes 2.1 m (with
RKO-LIO's default centred voxel sampler). None of the checks above sees it: the
slip is a slow pure translation, and the gyro agrees.

With `point_to_plane_diagnostics`, the RKO-LIO fork splits each registered scan into four
azimuth sectors, computes each sector's point-to-plane translation correction against the map
and that of the rest of the scan, and publishes the largest difference, in metres along the
directions both observe, on `rko_lio/sector_consistency` (`geometry_msgs/Vector3Stamped`:
`vector.x` the disagreement, `vector.y` the sector, -1 for none). A moving object pulls its
sector one way and the static scene another. The monitor (`sector_topic`) reads the median over
`sector.window_sec` (1 s), so single scans do not raise it; a rise counts one event, and the
check stays raised for `event_hold_sec` after the last scan above the threshold. With nothing
received the check stays OK and says so.

| Run (1 s median, largest) | Value | Warned |
| --- | ---: | ---: |
| Simulated truck alongside | 0.20 m | 4.0–13.3 s (slip at 6–13 s) and 53.7–63.7 s (truck pulling away) |
| Simulated truck overtaking | 0.18 m | 18.8–25.6 s and 33.6–54.7 s (slip at 36–50 s) |
| Simulated street, no truck / parked truck | 0.03 / 0.02 m | never |
| HILTI exp01 / exp07 (corridor) | 0.03 / 0.08 m | never |
| GEODE `tunnel4_gamma` (Livox Avia) | 0.05 m | never |
| UrbanNav-HK TST (Velodyne HDL-32E, 13 min of Hong Kong traffic) | 0.117 m | never |

The fork can also act on it: `sector_reject_disagreement: 0.12` (off by default) leaves the
sector out of registration and of the map update while the 1 s median is above the value, which
brings the simulated slips from 3.5 m and 2.1 m to 0.5 m and 0.1 m and leaves the real runs
above unchanged (identical poses)
([details](research/truck-alongside-simulation-2026-12.md#leaving-the-disagreeing-sector-out)).

Measured with RKO-LIO's default centred voxel sampler (`Thirdparty/rko_lio` at db6ccca). It
is an early warning: it fires while a truck closes in or pulls away, and with the hold its
warnings cover both simulated slips, but it is not a measure of the error, which it does not
estimate. The threshold was chosen on these runs.

![Real rosbag, UrbanNav-HK TST: the car waits at a junction while traffic moves beside it; the sector check stays under 0.12 m and the odometry moves a few centimetres while the car stands](assets/images/urbannav_sector_check_demo.gif)

The real recording with the most traffic we checked,
[UrbanNav-HK](https://github.com/IPNL-POLYU/UrbanNavDataset) Medium-Urban-1 (a car in Tsim Sha
Tsui, Hong Kong; 3.6 km, 13 min, buses and cars on every side;
[MP4](https://github.com/rsasaki0109/lidar_slam_ros2/blob/develop/ros/lidarslam/images/urbannav_sector_check_demo.mp4)),
did not drag RKO-LIO: over its ten stops of 4–62 s, several with traffic passing, the odometry moved at
most 5.7 cm, and the 1 s median peaked at 0.117 m while the car drove at 10 m/s with no local
error (the 10 s window around it, aligned to the SPAN-CPT ground truth: 0.10 m; over the drive's
windows the median is 0.04 m and the 90th percentile 0.11 m). So the check raised no warning
and `sector_reject_disagreement: 0.12` changed no pose. This shows the threshold does not fire in
dense real traffic; it does not show a real drag caught, which this recording does not contain.
The bag is made by `scripts/download_urbannav_hk.py` (LiDAR and IMU streamed out of the 35 GB
ROS 1 bag) and run with `ros/lidarslam/param/rko_lio_urbannav_hk.yaml`
([how the video is made](readme-media.md#real-traffic-urbannav-hk-docsassetsimagesurbannav_sector_check_demogif)).

A truck ray cast into the same real scans (`tools/readme_media/urbannav_demo/inject_truck.py`:
a 12 x 2.5 x 3.5 m box 1.5 m off the car's right flank, its points added and the real points
behind it removed) did not make one either. Coming up at 2 m/s, keeping pace for 20 s and
pulling ahead while the car drove at 9 m/s (drive time 80–133 s), it moved the odometry up to
1.7 m from the run without it (horizontally; 1.0 m of it sideways, 0.5 m vertically), and the
1 s median stayed at 0.113 m (0.107 m without it). That error is not drag: hiding the same
points without adding the truck's moved the odometry 2.3 m, adding the truck's points without
hiding any moved it 0.5 m. Crawling past at 2.5 m/s while the car stood at a junction
(688–704 s), it moved the odometry 1 cm. The sector check is for a moving object pulling the registration; losing half the
view is a different failure, which it does not see.

## Protecting the map: the odometry health gate

The monitor only reports. The backend can also act on an odometry failure
itself, with the same kinematic checks run on the odometry it builds the map
from (`core/include/graph_based_slam/odometry_health_gate.hpp`).
It is off by default; turn it on in the graph SLAM parameters:

```yaml
graph_based_slam:
  ros__parameters:
    use_odom_input: true
    odometry_health_gate_enable: true
```

| Parameter | Default | Meaning |
| --- | --- | --- |
| `odometry_health_gate_enable` | `false` | Turn the gate on (live node and `graph_slam_offline_runner`) |
| `odometry_health_gate_max_linear_speed` | `30.0` | Implied speed limit [m/s] |
| `odometry_health_gate_max_linear_accel` | `50.0` | Implied acceleration limit [m/s²] (a position jump); 0 = off |
| `odometry_health_gate_max_angular_rate` | `10.0` | Implied angular rate limit [rad/s]; 0 = off |
| `odometry_health_gate_recovery_sec` | `1.0` | Odometry time without a new anomaly before submaps are created again |
| `odometry_health_gate_use_imu` | `false` | Also compare the odometry rotation with the gyro (live: `/imu`; offline: `offline_imu_topic`, default `/imu`) |
| `odometry_health_gate_imu_mismatch_rad` | `0.35` | Rotation difference over 1 s that counts as a failure [rad] |
| `odometry_break_info_scale` | `1e-5` | Information scale of the adjacent edges spanning the failure |

With `odometry_health_gate_use_imu: true` the gate also runs the monitor's
gyro cross-check: the rotation angle the odometry reports over the last
second against the angle the gyro integrates over the same second. A
registration that turns the map slowly (a heading error built up over
half a second stays well under the 10 rad/s limit, and the position stays
continuous) is caught by this check alone. The angle is compared, not the
axis, so the IMU-to-base extrinsic does not matter. The live node subscribes
to `/imu` for it even when IMU preintegration is off; the offline runner reads
the bag's `offline_imu_topic`. Steps without gyro coverage are not judged.

What it does:

1. **No submaps from a failing odometry.** From the scan where a check
   fires until `recovery_sec` of odometry time after the last anomaly, no
   submap is created (offline, the dense scans of that window are not kept
   either), so scans placed with a wrong pose do not smear the map.
2. **A weak link across the failure.** The first submap after it is marked
   as a break. Every adjacent edge spanning the break keeps its odometry
   measurement but only `odometry_break_info_scale` of its information. A
   loop closure or GNSS anchor can then move the whole segment after the
   failure back into place instead of bending the graph around a stiff jump;
   the IMU rotation edge across the break is dropped, because its
   translation would be the jump. Without such a constraint the weak edge is
   the only link and the optimizer keeps the odometry as it is, so the map
   is never worse than without the gate. The edges are weakened, not
   removed, so the graph stays connected. A graph with a break is optimized
   with at least 50 Levenberg-Marquardt iterations (moving a nearly free
   segment by metres takes more than the usual 10; LM stops early once
   converged). At 1e-3 the weak edges still turned the segment about the
   loop; 1e-5 lets it move back as a whole.

The log shows `[odometry_health_gate] odometry failure (HEALTH_...)` when it
starts and `... odometry recovered after N rejected scans` when it ends. The
gate depends only on the odometry stream (its clock is the odometry stamp),
so offline runs stay deterministic.

`test_pose_graph_optimization` pins the effect on a synthetic out-and-back
run with a 3 m jump: with the break, the loop closes to within 5 cm and the
segment before the failure does not move; without it, the stiff chain keeps
more than 1 m of the jump.

### End to end

`scripts/generate_odometry_jump_bag.py` writes a synthetic bag of the
backend's inputs: a robot drives a 20 x 12 m loop through a room with boxes,
and 20 s in, its odometry jumps 2.5 m and 14° and never returns (scans
still come from the true pose). `graph_slam_offline_runner` with
`ros/graph_based_slam/param/graphbasedslam.yaml` and NDT finds the same closing
loop either way; the submap trajectory against the ground truth:

| Run | Position RMSE | Max error |
| --- | --- | --- |
| Odometry (raw) | 2.851 m | 5.019 m |
| Optimized, gate off | 0.574 m | 1.046 m |
| Optimized, `odometry_health_gate_enable: true` | **0.035 m** | **0.066 m** |

Without the gate the loop brings the end point home but bends the jump into
the whole lap; with it, the 12 scans of the failure window are dropped and
the segment after it moves back as a whole. The gated run is byte-identical
across repeated runs. The commands are in the script's docstring.

The gyro check on a rotation-only failure (`--jump-time 30 --jump-x 0
--jump-y 0 --jump-yaw 0.4 --ramp-sec 0.5 --pivot robot`: the heading turns
by 23° within half a second about the robot, the position stays
continuous, and the bag carries a 100 Hz `/imu`):

| Run | Position RMSE | Max error |
| --- | --- | --- |
| Odometry (raw) | 3.242 m | 7.859 m |
| Optimized, gate off | 2.624 m | 6.418 m |
| Optimized, gate on (kinematic checks only) | 2.624 m (never fires) | 6.418 m |
| Optimized, gate on + `odometry_health_gate_use_imu` | 2.181 m | 5.949 m |

Only the gyro check sees this failure (`HEALTH_ODOM_IMU_ROTATION_MISMATCH:
0.405 rad over 1.00 s`; 16 scans dropped; byte-identical across runs). The map no longer takes the
failing scans, but the trajectory improves little: the loops found after the
failure start from the drifted odometry, and NDT converges next to the
truth, not on it (against the ground truth, 11-44 is off by 6 m and 17°,
12-31 by 1.1 m and 14°). Re-anchoring a segment after a failure needs a
global search rather than a local registration: see
[relocalization](#relocalization-after-a-failure) below.

A loop can only undo a jump that its own acceptance limits allow:
`loop_max_translation_delta` / `loop_max_rotation_delta_deg` reject a loop
whose correction is larger (the `lidarslam.yaml` preset uses 0.5 m / 2°,
so there the gate keeps the failure out of the map but the segment after it
stays offset unless GNSS anchors it).

The older `submap_creation` teleport guard (a step over 100 m between
submaps is rejected) stays as it is; the gate catches the much smaller jumps
of a registration failure.

## Wrong loop closures: loop pruning

Loop edges already carry a robust kernel (`loop_edge_robust_kernel_type`,
Huber by default), which limits how hard one wrong loop pulls but still
lets it bend the graph. `loop_prune_inconsistent: true` removes it instead
(`optimizePoseGraph` in `pose_graph_optimization.hpp`, in the spirit of the
cycle-consistency checks of RRR / PCM, but on the optimized graph):

1. Optimize, then measure every loop against the optimized poses: the
   translation and rotation of `measurement^-1 * (T_from^-1 * T_to)`.
2. Take the loop furthest outside `loop_prune_max_translation` (0.5 m) /
   `loop_prune_max_rotation_deg` (5°) and optimize without it.
3. Keep it out only if, without it, it is still outside the limits, the
   other loops end up nearer their limits than it was, and at least one of
   them fits within both. Otherwise stop and keep the first result.
4. Repeat up to `loop_prune_max_rounds` (3) times.

One loop alone is never pruned (nothing to disagree with), and when the
chain is too stiff for any loop to close, none is pruned for it. Pruning
is redone from all loops at every optimization, so a loop is not lost for
good if later loops side with it. The log shows `[loop_prune] loop edge
A-B disagrees with the other loops; left out` (live: once per change);
`loop_edges.csv` still lists every loop. It costs one more optimization per
candidate, only when a loop is outside the limits.

`test_pose_graph_optimization` pins it on an out-and-back chain with three
right loops and one or two wrong ones (3 m / 2 m aside): the wrong loops are
dropped and the poses equal those optimized without them; a lone wrong
loop, consistent loops, and a drift the chain cannot close are left alone.
On the synthetic bags above it never prunes a right loop (the jump runs stay
byte-identical with it on). It cannot tell which loop is right when all are
wrong: in the rotation-failure run both loops are off, it drops the less
wrong one, and the error stays where it was (RMSE 2.26 m against 2.18 m).

## Relocalization after a failure

With the gate on, the segment after a failure hangs on weak edges until a
loop or GNSS places it. `relocalization_enable: true` places it itself
(`BackendCore::relocalizeSubmap` in `backend_core.hpp`, live node and
offline runner): the first `relocalization_max_attempts` (10) submaps after
a break are, one by one until one is found, searched for in the map built
before the break.

1. Source: the submap and up to `relocalization_source_submap_num` (3)
   before it, after the break. Target: the nearest
   `relocalization_max_target_submaps` (60) earlier submaps within
   `relocalization_target_radius_m` (40 m) of its stored position.
2. 3D-BBS (the vendored `Thirdparty/3d_bbs`, the same one
   `use_3d_bbs_for_scan_context` uses) searches the whole heading range and
   a ±`relocalization_search_margin_m` (15 m) translation window around the
   stored position, at the `three_d_bbs_min_level_res` /
   `three_d_bbs_max_level` resolution. The rotation window is centred on
   level ground, not on the stored heading, which is what may be wrong.
3. The loop registration refines that pose. It is accepted when the fitness
   is under `threshold_loop_closure_score`, at least
   `relocalization_min_overlap_ratio` (0.5) of the source has a target point
   within `loop_overlap_max_distance_m`, and the refinement moved the
   3D-BBS pose by at most `relocalization_max_refinement_shift_m` (3 m).
4. The earlier submap nearest the found pose and the query become a loop
   edge; across the weak break edges it moves the whole segment.

The log shows `[relocalization] submap N re-anchored on submap M:
correction X m / Y deg (...)`, or why an attempt failed. With
`relocalization_timeout_msec: 0` (the default) offline runs stay
byte-identical.

All four together on the two synthetic bags (graphbasedslam.yaml, NDT):

| Bag | Run | Position RMSE | Max error |
| --- | --- | --- | --- |
| 2.5 m / 14° jump | gate | 0.035 m | 0.066 m |
| | gate + relocalization | **0.010 m** | **0.017 m** |
| 23° heading failure | gate + gyro | 2.181 m | 5.949 m |
| | gate + gyro + relocalization | 1.920 m | 4.679 m |
| | gate + gyro + relocalization + loop pruning | **0.009 m** | **0.048 m** |

Relocalization finds the failure exactly (submap 30: 3.84 m / 22.9°, the
injected heading error is 22.9°; jump: 2.50 m / 14.3°). On the heading
failure the two wrong loops the drifted odometry produced still pull the
segment; loop pruning then drops both (12-31 and 11-44), because the
relocalization edge and the odometry disagree with them.

3D-BBS is the cost: with `three_d_bbs_num_threads: 1` (graphbasedslam.yaml)
one search took 14 s on the heading bag and 30 s on the jump bag (whole
heading range, ±15 m). Live, it runs in the loop search worker, so mapping
goes on, but loop search waits; give it more threads, a smaller window or
a `relocalization_timeout_msec` there.

## Limits

- The monitor node only reports; the gate repeats the kinematic and (with
  `odometry_health_gate_use_imu`) gyro checks itself. A slow drift that
  stays under every limit is not caught by either, and relocalization only
  runs after a break the gate made.
- Relocalization looks for the segment within the search window around
  its stored position; a robot whose odometry is off by more than
  `relocalization_search_margin_m`, or back in a place it has not mapped
  before the failure, is not relocalized (the segment then stays as the
  odometry put it, on weak edges).
- The blockage check counts near returns. On a deskewed or range-cropped
  cloud (such as `/rko_lio/frame`, which drops points under `min_range`)
  only the point count checks apply; point the monitor at the raw driver
  topic to check for blockage.
- The sector consistency check needs the RKO-LIO fork with `point_to_plane_diagnostics`;
  other frontends do not publish it. It has only been seen to fire on simulated trucks.
- Rates are measured on receive time, so offline playback faster than real
  time never reads as too slow, and the end of a bag reads as a timeout.

The checks are pure functions in
`core/include/graph_based_slam/slam_health_monitor.hpp`, covered
by `ros/graph_based_slam/test/test_slam_health_monitor.cpp`.
