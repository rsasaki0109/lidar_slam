# Depth cameras (2026-12)

GLIM takes the point clouds of depth cameras (Realsense L515, Azure Kinect) with the same parameters as a LiDAR's. Here,
clouds without point times were dropped unless `deskew: false` was set, and RKO-LIO's registration slides with a camera's
narrow view. Now `python -m lidarslam odometry`, `map`, `live` and `check-setup` take a depth camera, as a `PointCloud2`
or directly as its depth `Image` with the `CameraInfo`.

```bash
python3 -m lidarslam map <log> --lidar-topic /camera/depth/image_rect_raw --imu-topic /camera/imu \
  --odometry-params ros/lidarslam/param/depth_camera_odometry.yaml \
  --backend-params ros/lidarslam/param/depth_camera_graph.yaml --out <dir>
```

Set `extrinsic_lidar2base_quat_xyzw_xyz` and `extrinsic_imu2base_quat_xyzw_xyz` in a copy of the first file.
`python3 -m lidarslam check-setup <log> --params <file>` measures whether their rotation is right.

## What was added

- **`plane_odometry: true`**: the point-to-plane registration of [`lidar_only`](lidar-only-odometry-2026-12.md), with the
  IMU's help. The gyroscope predicts the turn between two scans, and the accelerometer levels the first scan. Off by
  default; on in `depth_camera_odometry.yaml` and for depth images. It is part of the Python package, not of the `rko_lio`
  ROS 2 node.
- **Depth images** (`core/python/lidarslam/depth_camera.py`): `16UC1`/`mono16` in millimetres and `32FC1` in metres, with
  the lens distortion of the `CameraInfo`. Pixels at depth steps are left out, where a camera mixes the depths of both
  surfaces. The settings are `depth_camera.*` parameters.
- **Scans without point times** are taken as measured at once when `deskew` is not set, with a notice.

## Results

ATE RMSE in metres after SE(3) alignment, odometry only (GLIM: after its global optimization), one run each. The
recordings are the public ones GLIM's author made with a handheld rig (50 to 58 s, 31 to 35 m). Only the Kinect was
looked at while this was written; the others were run once with the same parameters.

| Sensor | Depth from | RKO-LIO's registration | `plane_odometry` | `lidar_only` | GLIM (CPU) |
|---|---|---|---|---|---|
| Azure Kinect (development) | time of flight | 0.037 | 0.008 | **0.006** | 0.029 |
| Realsense L515 | time of flight | 0.787 | **0.070** | 0.072 | 2.18 |
| Realsense D455 | stereo | 7.07 | **1.96** | 7.13 | 8.75 |
| ZED2i (first 35 s, 23 m) | stereo | 1.62 | **0.26** | 0.92 | 1.55 |

- **Time-of-flight cameras work**, within centimetres over 30 m.
- **Stereo cameras are not reliable**, as GLIM's documentation says too. `plane_odometry`
  is the best of the four there, but not good enough for a map. Leaving out the far depth is no general remedy: with
  `max_range` 6 m the D455's error fell to 0.66 m, and the ZED2i's rose to 0.43 m.
- **GLIM ran with its default CPU parameters**, not tuned for these cameras, and without its GPU modules. Its lost runs do
  not show its best. On the L515's 10 Hz topic it reached 0.87 m, `plane_odometry` 0.080 m.
- `map` took 39 s for the 58 s of Kinect data on two cores, with 3 loops. `live` gives the same map.

Data: `bench_report/data/depth_camera_2026-12-31/`.

## Limits

- Only the odometry changed. Colour is not used: neither for tracking nor for the map.
- With a wall or floor alone in view, nothing holds the camera along it. There is no visual odometry to help.
- Depth images were tested on simulated images only; the public recordings have point clouds.
- `live` plays depth images from a log. The lifelong ROS 2 node takes a depth camera's `PointCloud2` only, and has not
  been run with one.
- The extrinsics matter: the values used here are those GLIM lists for each sensor.
- At 30 images a second RKO-LIO may print "Erratic body acceleration". It comes from the synthetic samples that hand it
  the pose, and changes nothing.
- On a spinning LiDAR `plane_odometry` gained nothing: 0.027 m on koide os0-32 against 0.025 m with RKO-LIO's own registration.
