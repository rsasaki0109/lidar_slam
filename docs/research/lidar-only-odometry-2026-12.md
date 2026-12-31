# Odometry without an IMU (2026-12)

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

RKO-LIO's own ICP iterations are switched off then. On three of four development pieces they gained nothing after this
registration, and they took a third of the time. The covariance comes from the plane matches of this
registration; its standard deviations were 0.82 to 1.08 times those of `point_to_plane_diagnostics` in the median, 0.5 to
1.6 times for single scans. With that parameter set, RKO-LIO computes them as before, which is slower.

## Results

ATE RMSE in metres, SE(3)-aligned, odometry only (no loops), one run each.

| Recording | with IMU | LiDAR only | GLIM CT, LiDAR only |
|---|---|---|---|
| **Not used for tuning** | | | |
| Oxford Spires observatory-quarter-01 (397 m) | 0.126 | **0.037** | 0.217 |
| Oxford Spires christ-church-03 (266 m) | **0.028** | 0.029 | 24.2 |
| KITTI 07 (114 s, vehicle) | 0.730 | **0.580** | 0.757 |
| **Development** | | | |
| Oxford Spires blenheim-palace-05 (386 m; tuned on parts of it) | **0.152** | 0.264 | 50.6 |
| koide os0-32 (47 s) | **0.025** | 0.026 | 0.048 |

- **It is not always as good as with the IMU.** On all of blenheim-palace-05 the error is 0.264 instead of 0.152 m, nearly
  all of it in height (0.259 m).
- **KITTI 07 is mixed.** The ATE is the lowest, but the relative translation error is 0.873 % (with IMU 0.876 %, GLIM
  0.754 %), and the rotation error is the largest of the three: 0.0062 deg/m against 0.0041 and 0.0047.
- **GLIM ran with the default parameters of its CT module**, not tuned for these recordings, so its two lost runs do not
  show its best. Its usual odometry uses an IMU and is
  not in this table; [this note](joint-registration-2026-12.md) has results with it.

Seconds of processing on two CPU cores, reading included (files already in memory), with another run on the other two cores:

| Recording | length | with IMU | LiDAR only |
|---|---|---|---|
| observatory-quarter-01 | 289 | 152 | 132 |
| christ-church-03 | 312 | 172 | 166 |
| blenheim-palace-05 | 339 | 135 | 157 |
| KITTI 07 | 114 | 70 | 68 |

The first version took 379, 364, 368 and 160 s, with the files still to be read from disk. The present one gives the same
trajectories to the last byte. GLIM CT, timed with that first version, took 323, 308, 308 and 133 s.

Data: `bench_report/data/lidar_only_odometry_2026-12-31/`. GLIM was run with the driver in
`bench_report/data/joint_registration_2026-12-31/`.

## Limits

- Gravity is not observed: the map is level only if the sensor starts level.
- The first scan cannot be deskewed, so a start in motion tilts or turns the odometry frame slightly.
- Parameters that need an IMU are ignored, with a notice, and so are the ICP iteration settings.
- Single scans can take longer than the average, above all those tried from other headings. Their times were not measured.
- The lifelong node's `lidar_only` path has not been run under ROS 2.
