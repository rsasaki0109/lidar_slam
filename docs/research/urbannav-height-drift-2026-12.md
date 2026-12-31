# UrbanNav-HK height drift: a LiDAR elevation offset (2026-12)

After the odometry frame was re-levelled
([covariance-scale note, side finding](odometry-covariance-scale-2026-12.md#side-finding-the-urbannav-odometry-frame-tilts)),
RKO-LIO on UrbanNav-HK TST (car, Velodyne HDL-32E, 13 min, 3.6 km loop) still climbed: the
odometry ended the loop 70 m above where it started, while the SPAN-CPT ground truth stays
within -1.4 to +2.4 m. The 2D APE RMSE was 2.34 m, the 3D APE 20.0 m. This note finds the
cause and the fix: the HDL-32E's beams read about 0.7° high.

![UrbanNav-HK: the odometry's height climbs 70 m over a flat 3.5 km loop; beams that read 0.7 degrees high make the road a shallow cone; with the correction the loop ends at its starting height](../assets/images/urbannav_height_drift.gif)

[MP4, 32 s](https://github.com/rsasaki0109/lidar_slam_ros2/blob/develop/ros/lidarslam/images/urbannav_height_drift.mp4)
([how it is made](../readme-media.md#urbannav-height-drift-roslidarslamimagesurbannav_height_driftmp4))

**Later:** `rko_lio_urbannav_hk.yaml` now also sets `gravity_alignment_subtract_motion` and turns the IMU by 0.32° in
pitch, which takes the largest height error from 13.3 to 6.1 m
([why](tunnel-wall-speed-2026-12.md#why-the-height-is-off-braking-looks-like-a-slope)). The numbers below are from
before that. The mounting was not the cause of the 70 m, but it has a share in what remained.

## What it is not: the IMU mounting

The climb is steady, 2.1 % of the distance driven (1.2° on average), and it depends little on
the heading: over 10 s segments a fit of `climb = c + a·cos(heading) + b·sin(heading)` gives
`c = 1.2°` with a heading-dependent part of 0.9°. A part that does not depend on the heading
points at the vehicle, not at a tilted world frame. Rotating the IMU-to-LiDAR extrinsic by
±1.2° in pitch, though, changed the loop's height range only from 75 m to 65 m (−1.2°) or
86 m (+1.2°), so the mounting is not the cause.

## What it is: the beam elevation

A spinning LiDAR whose beam elevation angles read high by `δ` sees flat ground as a shallow
cone, rising by `tan δ` per metre of range. Registered while the car moves forward, that cone
lifts the odometry at each scan, as with KITTI's HDL-64 (0.22°, the correction KISS-ICP and
CT-ICP apply). In the stopped UrbanNav scans the ground rises by 2.4 cm per metre of range
(43 scans, interquartile range 2.36–2.50 cm), about 1.4°. Kerbs and the road's camber bias
that fit upward, so it only says that a cone is there.

The RKO-LIO fork now has `lidar_elevation_offset_deg` (default 0): each point's elevation is
lowered by the offset in the LiDAR frame, before the extrinsic, keeping its range and azimuth.

| `lidar_elevation_offset_deg` | Loop end height | Height range | 3D APE RMSE | 2D APE RMSE |
|---|---|---|---|---|
| 0 (before) | +70.3 m | 0..75 m | 20.0 m | 2.34 m |
| 0.5 | +18.0 m | −8..26 m | 7.4 m | 2.36 m |
| 0.6 | +9.0 m | −11..18 m | 5.6 m | 2.47 m |
| **0.7** (now in `rko_lio_urbannav_hk.yaml`) | **−1.1 m** | −13..8 m | **4.3 m** | 2.50 m |
| 0.8 | −11.2 m | −16..3 m | 4.4 m | 2.61 m |
| 1.39 (the ground-cone fit) | −69.2 m | −69..0 m | 17.1 m | 3.49 m |

The 0 and 0.7 rows are the fork's parameter (0 gives the earlier run byte for byte); the others
are the same correction applied in Python before the odometry. The drive starts and ends at the
same place (2.2 m apart in the ground truth), so the offset is chosen without the ground truth:
the value at which the loop ends at its starting height, about 0.7°. The ground truth agrees
(lowest 3D APE at 0.7–0.8°). The 2D error grows a little (2.34 → 2.50 m).

## What remains

- The odometry's height still wanders by ±13 m around the loop. A single offset for all 32
  beams corrects the mean; each beam's own error is not modelled. The graph backend takes out
  part of it ([below](#with-the-graph-backend)).
- The value belongs to this sensor and this recording's calibration. Find
  another LiDAR's with the script below before setting it.
- The published UrbanNav numbers (sector check, truck ray cast, covariance scale) are
  measured again with the offset; see `docs/failure-detection.md` and the covariance note.

## Finding the value for another LiDAR

`scripts/calibrate_lidar_elevation.py` does this without a ground truth and without trying many
values. It runs the odometry at two offsets, takes the climb per metre driven wherever the car
returns to a place it left at least 100 m earlier, and solves for the offset with no climb:

```bash
python3 scripts/calibrate_lidar_elevation.py ~/urbannav_dl/bag \
  --params ros/lidarslam/param/rko_lio_urbannav_hk.yaml --out /tmp/elevation
```

Turn `gravity_alignment_subtract_motion` off in a copy of the parameters first: with it the offset hardly makes the
path climb, and the tool refuses. On this drive (7 min on 4 cores), with the settings of the time:

| Offset | Climb, median over about 918 revisits | 3D APE RMSE |
|---|---|---|
| 0 (probe) | +20.6 m/km | 20.0 m |
| 0.7 (probe) | +1.8 m/km | 4.27 m |
| **0.77 (its answer)** | +0.2 m/km | 4.23 m |

The quarters of the revisits give 0.64° to 0.83°, so read the answer as good to about 0.1°. The
shipped 0.7 is inside that range with the same error, and stays. The tool stops without an answer
when the drive does not return, or when the offset does not change the climb. It needs a course on
one level: stacked floors or a bridge crossed over and under look like revisits. It has been tried
on this recording only.

## With the graph backend

Everything above is the odometry alone. The course is a 1.8 km loop driven twice, so
`graph_based_slam` can close loops along the whole second lap, not only at the end.
`ros/lidarslam/param/lidarslam_urbannav_hk.yaml` is its configuration for this drive.

| | 3D APE RMSE | 2D APE RMSE | Height range | Lap 2 against lap 1, height | horizontal |
|---|---|---|---|---|---|
| Odometry | 4.27 m | 2.50 m | −13..8 m | 4.67 m | 4.30 m |
| **With loop closure** (69 loops) | **2.44 m** | **0.58 m** | −9..11 m | 0.60 m | 0.58 m |

The last two columns are the RMS difference between the errors of the two laps at the same
place (within 5 m in the ground truth): how well the second lap's map lies on the first. The
backend moves submaps, one per 1.5 m; the table applies each submap's correction to the
odometry pose of every scan, so both rows are scored on the same 786 ground-truth poses.

- **The elevation offset is still needed.** With `lidar_elevation_offset_deg: 0` the second lap
  runs 37 m above the first, outside the 20 m loop search range: no loop is found and the 3D APE
  stays at 20.0 m.
- **Loops do not remove the rest.** Both laps make the same height error at the same place to
  within 0.6 m, and a loop only says that the laps agree. The remaining height error is 2.4 m RMS.
- **Registration has to reach 6 m.** The second lap starts about 6 m off, almost all of it
  height. The MID-360 walking preset's 0.5 m correspondence distance had found no loop when that
  run was stopped (30 submaps into the second lap); 3 m and 5 m give the same trajectory error.
- **The edge weights are the walking preset's, not tuned here.** With the loops kept fixed, 0.1
  and 10 times the odometry's rotation weight, 0.1 times its translation weight and 50 times the
  loops' translation weight give 3D 2.24–2.52 m and 2D 0.53–0.92 m.
- **The 15 m limit on a loop's correction rejects good loops here, without harm.**
  `loop_max_translation_delta` is the translation of a transform about the map origin, so 2–3° of
  rotation exceeds it at 500 m from the origin. Lifting it gives 77 loops instead of 69 and the
  same trajectory error.
  On an 8.8 km drive it does harm: [below](#longer-drives-loops-that-were-thrown-away).
- The window refinement after the pose graph changes neither error (3D 2.44 m, 2D 0.59 m).
- One and two registration threads give the same loops, byte for byte. Odometry, backend and the
  map bundle take 9 min for the 13 min drive (4 cores).

## Longer drives: loops that were thrown away

On Odyssey CountryRoad2 (car, 8.8 km through open fields, the second half back along the same road) the same settings closed only 31 loops,
none after 5.2 km, and the result was no better than the odometry. Two things stopped them, and a third kept the loops from
correcting the drive:

- **The 15 m limit.** 0.6° of rotation moves the map origin by 30 m when the car is 3 km away. 72 loops with a good fit were rejected for it.
  `loop_translation_delta_at_query: true` measures the correction at the submap.
- **The search range.** Loops were looked for around the odometry's position. On the way back that ends up more than 20 m away from the first
  pass, although the loops so far have already tied the two passes together.
  `loop_search_from_optimized_poses: true` optimizes the graph after every loop and looks around the corrected position.
- **The optimizer stopped too early.** Every pose graph got 10 steps; this one needs about 30. `pose_graph_iterations: 100` lets it converge
  (it stops by itself; since then the default), with `gravity_prior_info: 1000.0` against the height error that alone brings (below).

| CountryRoad2 | Loops | Last loop at | 2D ATE | Median distance between the two passes, 7.0–8.8 km |
|---|---|---|---|---|
| Odometry | | | 14.7 m | 31.0 m |
| Both off | 31 | 5.2 km | 14.7 m | 31.0 m |
| No translation limit (100 km) | 104 | 6.9 km | 13.9 m | 26.2 m |
| Both on | 206 | 8.8 km (the end) | 6.4 m | 0.5 m |
| **Both on, optimizer converged, gravity prior** | 207 | 8.8 km | **1.6 m** | **0.4 m** |

- "Distance between the two passes" is the error of the submap's position relative to the closest submap of the first pass.
- The reference agrees with every loop to within 0.9 m and 0.34° (median 0.20 m and 0.14°): no wrong loop was let in.
- **Correction.** This note first said that the 6.4 m left were the first pass's heading drift, which loops cannot remove. That was wrong: they were
  an optimization that had not converged. Converged, each half of the drive alone also fits the reference better than the odometry (2D 3.1 → 1.4 m and
  2.1 → 1.5 m), where after 10 steps it fitted worse (5.0 and 4.8 m).
- **UrbanNav-HK**: the two search settings change nothing (2D 0.69 m, 3D 1.00 m with both off, 85 loops, and with both on, 84 loops), as the
  odometry stays within the search range on the second lap. Converging helps there too: 2D 0.60 m, 3D 0.83 m. The odometry alone has 2.01 and 2.18 m.
- **Converge only with the gravity prior.** Without it the graph tilts as it converges, and the largest height error grows. With it:

  | Largest height error | 10 steps | Converged | Converged, gravity prior |
  |---|---|---|---|
  | CountryRoad2 | 0.7 m | 6.5 m | 1.2 m |
  | UrbanNav-HK | 4.8 m | 7.6 m | 2.5 m |

  `gravity_prior_info` of 100 to 10000 gives the same 2D error to 0.02 m.
- The preset's two registration threads do not repeat exactly here: two runs of the same build pick a neighbouring submap for some loops. With
  `ndt_num_threads: 1` they repeat. Each row of the table is one run with two threads.
- The two search settings and the gravity prior are off by default and set in `lidarslam_urbannav_hk.yaml`. [More drives](#drives-the-settings-were-not-chosen-on) are below; the reference LiDAR and IMU settings are in
  [the tunnel note](tunnel-wall-speed-2026-12.md#the-imus-pitch-without-a-ground-truth).

## Drives the settings were not chosen on

Three more drives, with every setting left as it was. Odyssey uses the LiDAR and IMU settings of CountryRoad2; Whampoa is UrbanNav-HK-Deep-Urban-1
with `rko_lio_urbannav_hk.yaml`. One run each.

**Whampoa** (26 min, 4.5 km between high-rises, ends where it starts, 1.1 km driven twice):

| | Loops | 2D ATE | 3D ATE | Largest height error |
|---|---|---|---|---|
| Odometry | | 5.19 m | 5.29 m | 3.8 m |
| Search settings off, 10 steps | 47 | 5.03 m | 5.13 m | 3.8 m |
| Search settings on, 10 steps | 47 | 5.02 m | 5.13 m | 3.8 m |
| **The preset** (converged, gravity prior) | 51 | **0.99 m** | **1.20 m** | 4.5 m |

- The optimizer steps are what counts here: 47 good loops are worth 0.2 m after 10 steps.
- The largest disagreement between two passes of a place falls from 22 to 1.1 m. Each loop is as long as the ground truth says, to 0.7 m.
- The largest height error, measured from the start, grows, while the height's standard deviation falls from 1.22 to 0.69 m.

**Odyssey InnerCity1 and Suburb1** never come back to a place, so they say nothing about loops, only that none is made up: 0 loops in both, and the same
trajectory as with the old settings. The odometry's 2D ATE is 0.50 m over 1.3 km and 9.28 m over 4.5 km; the latter is mostly heading, about 1.5°.

## Why 100 steps are the default

`pose_graph_iterations` was raised from 10 to 100 for every configuration. It is a limit: the optimizer stops when it has converged. The gravity prior stays off,
as it needs an odometry that an IMU keeps level. All rows below are without it.

| 3D ATE | Configuration | Loops | Odometry | 10 steps | 100 steps |
|---|---|---|---|---|---|
| RTK-SLAM construction 1 (handheld MID-360) | `lidarslam_mid360_rko_graph` | 6 | 0.206 m | 0.239 m | 0.208 m |
| RTK-SLAM construction 2 (handheld MID-360) | `lidarslam_mid360_rko_graph` | 5 | 0.061 m | 0.068 m | 0.064 m |
| NTU VIRAL tnp_01 (drone) | `lidarslam_ntu_viral` | 9 | 1.566 m | 1.592 m | 1.592 m |
| HILTI exp01 (handheld, building site) | `lidarslam` | 0 | 0.060 m | 0.060 m | 0.060 m |
| UrbanNav-HK (car, 3.6 km) | `lidarslam_urbannav_hk` | 84 | 2.18 m | 1.00 m | 0.73 m |
| CountryRoad2 (car, 8.8 km) | `lidarslam_urbannav_hk` | 206 | 14.7 m (2D) | 6.42 m | 1.64 m |

- The four short recordings have the same loops in both columns, found with one registration thread. The building sites are judged on 16 and 13 surveyed points, so millimetres mean nothing.
  tnp_01 converges within 10 steps. HILTI closes no loop here and says nothing.
- **On the two long drives the largest height error grows** (4.8 to 7.6 m and 0.7 to 6.5 m) unless `gravity_prior_info` is set. Set it for long drives with an IMU.
- **With a GNSS receiver tens of metres off and no gravity prior** (the M8T below, in UrbanNav-HK) more steps make the 2D ATE worse, 1.25 to 2.50 m.
- Time: no difference on the short recordings. One optimization of the 8.8 km graph takes about 2 s more; the preset, which optimizes after every loop, took 1007 instead of 818 s for that drive
  (one run each).
- The browser backend, `lidarslam`'s Python pose graph function and the tool that joins recordings of several days keep 10 steps; they were not measured.

## Keeping up in the live node

Everything above was run offline. Played in real time into the ROS 2 nodes (RKO-LIO's `online_node` and `graph_based_slam_node`, 4 cores), UrbanNav-HK gives the same loops and the same
trajectory as offline, and no scan is lost after the start-up. But the loop search fell up to 11.7 s behind, more the longer the drive: every loop solved the whole graph again from the odometry.

The optimization after each loop now goes on from the solution before it. That alone saves nothing (2718 instead of 2775 steps over the drive), for two reasons, so two more things changed with it:

- **The first damping.** The optimizer began so cautiously that the long bends of the graph did not move for the first 10 to 20 steps. It now begins with 1e-4.
- **When to stop.** It went on until no digit changed. It now stops when a step improves the error by less than 1e-9 of it. Stopping early without the smaller damping would be wrong: on CountryRoad2 it ended up
  to 0.97 m from the solution.

| | From the odometry | From the last solution |
|---|---|---|
| UrbanNav-HK, 83 optimizations together | 119 s, 2775 steps | 21 s, 581 steps |
| The longest of them | 3.5 s | 0.65 s |
| Loop search behind the live scans, largest (95 % of the submaps) | 11.7 s (6.3 s) | 3.1 s (1.1 s) |
| CPU time of `graph_based_slam_node` | 305 s | 186 s |
| UrbanNav-HK offline, 2D / 3D ATE | 0.62 / 0.83 m | 0.62 / 0.83 m |
| CountryRoad2 offline, 2D / 3D ATE | 1.62 / 1.64 m | 1.63 / 1.65 m |

- With the same loops the two solutions differ by at most 1.4 mm (UrbanNav-HK with the preset's and with the default weights, and the last graph of CountryRoad2).
- The optimization that writes the map still starts from the odometry with the old damping, so the result does not depend on the path to it.
- One live run each, with scans thinned to 0.2 m as `download_urbannav_hk.py` writes them. The live runs lost the first 2 to 11 scans while the nodes started.

**With a GNSS receiver** the same holds. The yaw alignment gives each optimization the odometry in a slightly different frame, but the last solution is already where the anchors want it, so the next one
goes on from there. UrbanNav-HK, live, with the recorded fixes of the F9P (`gnss_robust_kernel_delta: 2.0`, the default `gnss_info_weight`), one run each:

| | From the odometry | From the last solution |
|---|---|---|
| Loop search behind the live scans, largest (95 % of the submaps) | 7.4 s (4.2 s) | 3.6 s (1.1 s) |
| CPU time of `graph_based_slam_node` | 300 s | 199 s |
| 2D / 3D ATE | 1.11 / 1.15 m | 1.10 / 1.14 m |

With the same loops the two solutions differ by at most 3.3 mm, for the F9P and the M8T, on UrbanNav-HK and on CountryRoad2 (simulated fixes; only the last graph compared). These runs
predate the [shared weight](#fixes-share-their-weight) below, with which the trajectory is better.

## Adding a GNSS receiver

`use_gnss` was measured on the same two drives, with the loops of the runs above and `gnss_robust_kernel_delta: 2.0`.

- **UrbanNav-HK** comes with recordings of real receivers. Used are the positions the receivers computed themselves (NMEA), with their own accuracy estimate
  (u-blox `PUBX,00`).
- **CountryRoad2** has no such recording. Its `navsatfix.txt` comes from the reference system, so using it would be using the answer. The rows below are **simulated**:
  the reference plus the errors the receivers made in Hong Kong, second by second.

| 2D ATE, optimizer converged | no GNSS | u-blox F9P (median error 2.4 m) | u-blox M8T (median error 36 m) |
|---|---|---|---|
| UrbanNav-HK, real receivers | 0.60 m | 0.60 m | 1.11 m |
| CountryRoad2, simulated | 1.62 m | 1.43 m | 8.89 m |

(`gravity_prior_info: 1000.0`, `gnss_info_weight: 0.03`.)

- **`gnss_info_weight: 0.03` was needed here**: at the default weight of 1 the F9P made UrbanNav-HK worse, 1.15 m. [Since then](#fixes-share-their-weight) the backend does this itself; leave the weight at 1.
- A better receiver adds little to the shape of a drive that closes loops. It does place the map on the earth, to about 2 m here.
- **Without loops** the F9P takes CountryRoad2 from 14.7 to 2.4 m (simulated; no gravity prior), but only when the optimizer converges: 10 steps leave 12.8 m.
- **A receiver that is tens of metres off in a city does harm**, also with the low weight and the robust kernel: the M8T gives its error as 7 m (median)
  where it is 36 m.
- GNSS is off in the preset. With RTK fixes use `lidarslam_rtk_gnss.yaml`'s weights instead.

### Fixes share their weight

The backend took the fixes as independent, but a receiver's error lasts: in the Whampoa recordings its correlation is still 0.4 to 0.8 after 30 s. A minute of fixes then pulled like 60 measurements. Now the anchors within
`gnss_correlation_time_sec` (30 s) share the weight of one. The robust kernel, on by default (`gnss_robust_kernel_delta: 2.0`, was 0), keeps its limit in metres; with the limit left in units of the
lowered weight, the M8T gives 0.73 instead of 0.60 m on UrbanNav-HK. RTK-like fixes keep their weight.

2D ATE with the default GNSS settings before and after:

| Receiver (median error) | Drive | No GNSS | Before | After | No loops, no GNSS | Before | After |
|---|---|---|---|---|---|---|---|
| F9P (2.4 m) | UrbanNav-HK | 0.62 m | 1.11 m | **0.61 m** | 2.12 m | 1.88 m | **1.56 m** |
| Mi 8 phone | UrbanNav-HK | 0.62 m | 2.16 m | **0.62 m** | 2.12 m | 4.23 m | **2.18 m** |
| M8T (36 m) | UrbanNav-HK | 0.62 m | 44.8 m | **0.60 m** | 2.12 m | 54.1 m | **3.48 m** |
| F9P, simulated | CountryRoad2 | 1.62 m | 1.51 m | 1.55 m | 14.7 m | 3.25 m | **2.10 m** |
| Mi 8, simulated | CountryRoad2 | 1.62 m | 3.11 m | **1.82 m** | 14.7 m | 5.79 m | **3.39 m** |
| M8T, simulated | CountryRoad2 | 1.62 m | 76.9 m | **4.43 m** | 14.7 m | 96.4 m | **25.6 m** |
| F9P (2.4 m) | Whampoa | 0.99 m | 1.42 m | **0.97 m** | 5.19 m | 1.77 m | **1.19 m** |
| Mi 8 phone (8.9 m) | Whampoa | 0.99 m | 3.47 m | **1.77 m** | 5.19 m | 4.39 m | **2.03 m** |
| M8T (35 m) | Whampoa | 0.99 m | 26.0 m | **1.12 m** | 5.19 m | 28.1 m | **2.81 m** |

- The 30 s were chosen on the first two drives (10 and 100 s are nearly as good) and fixed before Whampoa was looked at. A fourth recording, the F9P behind a splitter, behaves like the F9P.
- The table solves only the pose graph, with the submaps and loops of the runs above. The whole offline pipeline, run for the F9P on both drives and the M8T on UrbanNav-HK, agrees to 0.04 m (0.2 m for the 44.8 m).
- **RTK**: on RTK-SLAM Stadtgarten 2 (recorded RTK fixes, 19 surveyed points, SE3-aligned) `lidarslam_rtk_gnss.yaml` gives the same trajectory byte for byte, 0.072 m. The default backend with `use_gnss`, whose robust kernel was off,
  improves from 1.23 to 0.44 m, still worse than 0.30 m without GNSS: use the preset.
- **A receiver that claims 5 to 7 m and is off by 35 m still does harm** on a long drive, though much less.
- Whoever lowered `gnss_info_weight` for this reason should set it back to 1. `gnss_correlation_time_sec: 0.0` and `gnss_robust_kernel_delta: 0.0` bring the old behaviour back.

### Coming back with too much drift

The good result on Whampoa was partly luck. The drive returns to its start about 10 m off, and GICP corrects a few metres at most: from there it settles in a wrong local minimum, the loop is rejected, the drift stays, and every later loop fails in the same way.
Whether the first one succeeds depends on details. The run from the recording gives 0.99 m, a replay with its scans thinned to 0.1 m gives 4.1 m.

`loop_coarse_alignment` acts when every loop candidate of a query has failed. It marks the 1 m cells that hold something upright around the robot and around the nearest candidate, tries every shift within `range_of_searching_loop_closure` and
±4° of heading, and registers again from the best one. A match must cover 70 % and beat every place more than 3 m away by a fifth; the usual limits on loops still apply afterwards. On an open road several shifts fit equally well, and nothing is tried.

Replays of the thinned recordings, with random heading drift added to the odometry (0.005 or 0.02° per √m). 2D error at the submaps:

| Drive | Runs | Without | With |
|---|---|---|---|
| Whampoa | as recorded + 7 | 0.83 to 1.21 m in five runs, **4.0, 4.2 and 4.4 m in three** | 0.79 to 1.21 m |
| UrbanNav-HK | as recorded + 3 (0.02°) | 0.35 to 0.53 m | 0.35 to 0.50 m |
| CountryRoad2 | as recorded + 2 (0.005°) | 1.46, 2.01, 2.30 m | 1.46, 2.01, 2.31 m |

- No loop was wrong with or without it: the distance between the two submaps of a loop is within 1.0 m of the ground truth.
- `loop_edge_dedup_index_window` does not matter here. The car preset searches at every 10th submap, beyond the window of 8; with every 4th, a window of 2 instead of 8 gives 0.36 instead of 0.35 m on UrbanNav-HK.
- The thresholds were set from pairs of places on the same drives; the next section tries others. It stays off outside the car preset.

#### On drives it was not made on

Four KITTI raw drives through residential streets, the ones of odometry sequences 00, 05, 06 and 07 (3.7, 2.2, 1.2 and 0.7 km), with the backend settings of the car preset. No front end ran here: the odometry is the recording's own GNSS/INS trajectory plus random heading
drift of 0, 0.05, 0.1 or 0.2° per √m, 11 runs a drive, and the trajectory without the drift is the reference.

- In 41 of the 44 runs the loops and the 2D error are the same with and without the search. Up to 0.05° GICP reaches the loops alone.
- Three runs differ. Sequence 05 at 0.1° falls from 5.58 to 1.55 m and 00 at 0.2° from 4.23 to 2.56 m. Another run of 00 at 0.2° gets one more right loop and stays lost, at 20.0 and 20.2 m.
- At 0.2° seven of the 16 runs keep an error above 4 m with it. Most of the places they miss are more than 20 m away in the estimate, outside `range_of_searching_loop_closure`, and some right answers of the search were refused by the gates after it.
- It added no wrong loop. One run of 00 at 0.2° has two, with and without it: a parallel street 20 m away was taken for the same one (fitness 0.6, overlap 0.7 to 0.8).

Odyssey InnerCity1 and Suburb1 never come back to a place, so they were not run again.

UrbanNav-HK played in real time into the ROS 2 nodes, one run with the search on: it started 17 times, the loop search was at most 3.0 s behind the live scans (95 % within 1.2 s; 3.1 and 1.1 s before), `graph_based_slam_node` used 207 s of CPU instead of 186 s, and the error stays 0.62 m
(2D) and 0.83 m (3D).

### A parallel street taken for the same one

The two wrong loops of sequence 00 above passed every gate: fitness 0.61 and 0.59 (right loops of the car drives reach 1.0) and overlap 0.80 and 0.71 (right ones go down to 0.80). The ground and the house fronts along the street fit either way. The walls, trees and poles around it do not.

`loop_min_upright_overlap` (0.8 in the car preset, off by default) compares those. It cuts the registered clouds into 1 m cells seen from above, takes the cells with points at three heights or more, and asks how many within 60 m of the query lie on such a cell of the candidate (half for the
cell next to one).

- The wrong matches put the car within 5 m of the earlier pass and share 0.69 to 0.76 of the cells. Right loops that close share 0.81 or more on the drives here.
- From another lane the other sides of things are seen, so right loops 17 m apart on a divided road share only 0.62 to 0.74. The share needed therefore falls by 0.02 for each metre beyond 5 m between the two passes. A fixed 0.8 threw away up to 8 right loops of a KITTI run.
- 800 pairs of different places (12 to 150 m apart, the streets within 8° of parallel or square) were laid on each other with an error of up to 8 m and registered. Six passed the fitness limit; they share 0.43 to 0.70.
- A place with fewer than 50 such cells is not judged. On CountryRoad2 that was 51 of 1503 candidates.

The threshold and its fall with the distance were set on the KITTI drives. The same replays with and without the gate:

| Drive | Runs | Change |
|---|---:|---|
| KITTI 00, 05, 06, 07 | 44 | 43 the same; one loses its two wrong loops and nothing else |
| UrbanNav-HK | 4 | the same, no loop rejected |
| UrbanNav-HK Whampoa | 8 | the same, no loop rejected |
| Odyssey CountryRoad2 | 3 | no loop rejected, 2D error the same within 0.01 m |

The run that loses its wrong loops stays lost: its drift is more than the search covers, and its 2D error is 16.2 m instead of 15.5 m.
UrbanNav-HK and CountryRoad2 were run with the fixed 0.8, which is stricter; it rejected nothing there.

## Reproduce

```bash
python3 tools/readme_media/urbannav_demo/run_urbannav_odometry.py ~/urbannav_dl/bag /tmp/off.csv
python3 tools/readme_media/urbannav_demo/run_urbannav_odometry.py ~/urbannav_dl/bag /tmp/no_offset.csv \
  --set lidar_elevation_offset_deg=0
```

The backend, and the APE of the odometry and of the corrected trajectory:

```bash
python3 -m lidarslam map ~/urbannav_dl/bag --out /tmp/urbannav_map \
  --odometry-params ros/lidarslam/param/rko_lio_urbannav_hk.yaml \
  --backend-params ros/lidarslam/param/lidarslam_urbannav_hk.yaml
PYTHONPATH=. python3 scripts/densify_corrected_trajectory.py --raw /tmp/urbannav_map/odometry_tum.txt \
  --corrected /tmp/urbannav_map/trajectory_optimized.tum --output /tmp/urbannav_map/dense.tum
for t in odometry_tum.txt dense.tum; do
  python3 scripts/ape_from_tum.py --ref ~/urbannav_dl/gt_enu_tum.txt --interpolate \
    --est /tmp/urbannav_map/$t --out /tmp/urbannav_map/ape_$t
done
```
