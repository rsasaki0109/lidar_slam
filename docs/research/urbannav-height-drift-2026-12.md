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

- The height still wanders by ±13 m around the loop. A single offset for all 32 beams
  corrects the mean; each beam's own error is not modelled.
- The value belongs to this sensor and this recording's calibration. Check another LiDAR the
  same way (drive a closed loop, or compare the ground's slope against its range at stops)
  before setting it.
- The published UrbanNav numbers (sector check, truck ray cast, covariance scale) are
  measured again with the offset; see `docs/failure-detection.md` and the covariance note.

## Reproduce

```bash
python3 tools/readme_media/urbannav_demo/run_urbannav_odometry.py ~/urbannav_dl/bag /tmp/off.csv
python3 tools/readme_media/urbannav_demo/run_urbannav_odometry.py ~/urbannav_dl/bag /tmp/no_offset.csv \
  --set lidar_elevation_offset_deg=0
```
