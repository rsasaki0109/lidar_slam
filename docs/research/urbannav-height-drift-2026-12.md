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
none after 5.2 km, and the result was no better than the odometry. Two things stopped them:

- **The 15 m limit.** 0.6° of rotation moves the map origin by 30 m when the car is 3 km away. 72 loops with a good fit were rejected for it.
  `loop_translation_delta_at_query: true` measures the correction at the submap.
- **The search range.** Loops were looked for around the odometry's position. On the way back that ends up more than 20 m away from the first
  pass, although the loops so far have already tied the two passes together.
  `loop_search_from_optimized_poses: true` optimizes the graph after every loop and looks around the corrected position.

| CountryRoad2 | Loops | Last loop at | 2D ATE | Median distance between the two passes, 7.0–8.8 km |
|---|---|---|---|---|
| Odometry | | | 14.7 m | 31.0 m |
| Both off | 31 | 5.2 km | 14.7 m | 31.0 m |
| No translation limit (100 km) | 104 | 6.9 km | 13.9 m | 26.2 m |
| **Both on** | 206 | 8.8 km (the end) | **6.4 m** | **0.5 m** |

- "Distance between the two passes" is the error of the submap's position relative to the closest submap of the first pass.
- The reference agrees with every loop to within 0.9 m and 0.34° (median 0.20 m and 0.14°): no wrong loop was let in.
- The 6.4 m left are the first pass's heading drift. Loops tell that the passes agree, not which one is right: each half of the drive alone fits
  the reference less well than before (2D 3.0 → 5.0 m and 2.1 → 4.8 m).
- **On UrbanNav-HK nothing changes**: the odometry already stays within the search range on the second lap.
  With today's odometry settings, 2D 0.69 m and 3D 1.00 m with both off (85 loops) and with both on (84 loops); the odometry alone has 2.01 and 2.18 m.
- The preset's two registration threads do not repeat exactly here: two runs of the same build pick a neighbouring submap for some loops. With
  `ndt_num_threads: 1` they repeat. Each row of the table is one run with two threads.
- Both settings are off by default and on in `lidarslam_urbannav_hk.yaml`. This is one long drive; the reference LiDAR and IMU settings are in
  [the tunnel note](tunnel-wall-speed-2026-12.md#the-imus-pitch-without-a-ground-truth).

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
