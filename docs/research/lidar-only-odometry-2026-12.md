# Odometry without an IMU (2026-12)

Status: the held-out Oxford Spires runs are still being measured; the results below are incomplete.

`lidar_only: true` runs the odometry of the Python package and of the lifelong node on the LiDAR alone. A log without any
IMU topic does so by itself, with a notice. The `rko_lio` ROS 2 node is unchanged and still needs an IMU.

```bash
python3 -m lidarslam odometry <log> --params <file> --out <dir> --lidar-only
```

## How it works

`core/src/lidar_only_odometry.cpp` registers each scan in continuous time, as CT-ICP and GLIM's `odometry_estimation_ct` do:
it estimates the pose at the scan's end and the motion during it, first on a coarse map, then on RKO-LIO's local map.
RKO-LIO gets the deskewed scan and synthetic IMU samples that make it predict that pose. When a scan fits worse than usual,
other headings are tried too: a walking step can reverse the yaw rate between two scans.

## Results so far

ATE RMSE in metres, SE(3)-aligned. The settings were chosen on the first two rows; KITTI 07 was not used for tuning.

| Recording | with IMU | LiDAR only | GLIM CT, LiDAR only |
|---|---|---|---|
| koide os0-32 (47 s), development | 0.025 | 0.026 | 0.048 |
| blenheim-palace-05, first 30 s, development | 0.042 | 0.026 | not run |
| KITTI 07 (110 s, vehicle) | 0.730 | 0.580 | 0.757 |

On KITTI 07 the relative translation error is 0.873 % (with IMU 0.876 %, GLIM 0.754 %), and the rotation error is the
largest of the three: 0.0062 deg/m against 0.0041 and 0.0047.

## Limits

- Gravity is not observed: the map is level only if the sensor starts level.
- The first scan cannot be deskewed, so a start in motion tilts or turns the odometry frame slightly.
- Parameters that need an IMU are ignored, with a notice, and so are the ICP iteration settings.
- KITTI 07 took 160 s for 110 s of data on two CPU cores, slower than real time (with IMU 76 s, GLIM 133 s).
- The lifelong node's `lidar_only` path has not been run under ROS 2.
