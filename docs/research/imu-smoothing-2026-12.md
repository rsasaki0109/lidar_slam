# The IMU in the map: levelling the odometry before the pose graph (2026-12)

## Finding

GLIM keeps the IMU in its global mapping: neighbouring submaps are tied by IMU factors, with velocities and biases as
unknowns, so gravity holds the whole map level. Here the IMU ended at the odometry, whose attitude drifts by some tenths
of a degree over minutes. That bends the height of the map. `imu_smoothing` (off by default) closes this gap: before the
final pose graph, the odometry of the whole run and all IMU samples are solved together.

- **With loops the ATE fell on all six recordings**, by 0.003 to 0.07 m. Two of them were run after the settings were
  fixed (christ-church-03 0.027 to 0.018 m, KITTI 07 0.578 to 0.555 m).
- **Without loops it can make a good odometry worse.** On christ-church-03 the odometry alone went from 0.028 to 0.048 m,
  on keble-college-05 from 0.052 to 0.125 m. The balance between odometry and IMU is a compromise, so use it with loops.
- **The map comes out level.** christ-church-03 was started while moving, and its odometry frame was 11 degrees off.
- **It costs little**: about 0.1 s for ten minutes of data.
- It acts on the **final** map only. The pose while driving, and the live ROS 2 node `graph_based_slam`, do not use it.

## Real recordings

ATE RMSE after SE(3) alignment, in metres, one run each. "Loops" is the present loop search; both columns use the same
loop edges.

| Sequence | Length | odometry | odometry, smoothed | loops | loops, smoothed | loops + joint | loops + joint, smoothed | GLIM (CPU) |
|---|---|---|---|---|---|---|---|---|
| blenheim-palace-05 (development) | 386 m | 0.152 | 0.126 | 0.035 | **0.033** | 0.056 | 0.058 | 0.253 |
| bodleian-library-02 (development) | 689 m | 0.790 | 0.201 | 0.172 | **0.103** | 0.195 | 0.177 | 1.306 |
| observatory-quarter-01 (development) | 397 m | 0.126 | 0.066 | 0.124 | 0.062 | 0.068 | 0.053 | **0.038** |
| keble-college-05 (development) | 706 m | 0.052 | 0.125 | 0.050 | **0.040** | 0.054 | 0.054 | 0.162 |
| christ-church-03 | 266 m | 0.028 | 0.048 | 0.027 | **0.018** | 0.027 | - | 0.061 |
| KITTI 07 (car, Velodyne) | 695 m | 0.730 | 0.768 | 0.578 | **0.555** | - | - | - |
| os0-32, Koide's handheld recordings | 27 m | 0.025 | 0.025 | no loops | no loops | - | - | - |

On KITTI 07 the relative errors with loops fell from 0.715 to 0.620 % and from 0.0036 to 0.0024 deg/m. The GLIM column
is its global mapping as described in the [joint registration note](joint-registration-2026-12.md): default settings,
not tuned for this sensor, while ours were chosen partly on these sequences. It is still better on
observatory-quarter-01.

With `joint_registration` the smoothing helps on two sequences and changes little on two; the joint registration is still no
improvement where the loops are good.

## How it works

`core/include/graph_based_slam/imu_smoothing.hpp`.

- A keyframe about every second has a pose, a velocity and the accelerometer and gyro biases. The odometry's relative
  poses and the preintegrated IMU (Forster et al.) join each to the next. The biases may barely wander.
- The equations are block tridiagonal, so the time grows linearly with the length. Gauss-Newton takes 4 to 6 steps.
- The first pose keeps its position and heading; roll and pitch are free. So the trajectory comes out level.
- The submaps' odometry poses are then replaced by the smoothed ones, and loops, GNSS and the other constraints work as before.
  GLIM instead puts the IMU factors into the same graph as the registration. Two stages leave the pose graph as it is.

The odometry is used unchanged, with a warning that says why, when it failed during the run, when the IMU covers less
than half of it, when the accelerometer reads gravity neither in m/s² nor in g, or when the solution needs biases no IMU
has (a wrong `extrinsic_imu2base_quat_xyzw_xyz`, or clocks that differ).

### What did not work

- Giving only the corrected up direction to the existing `gravity_prior_info`: better on observatory-quarter-01 (0.124 to
  0.072 m), worse on blenheim-palace-05 (0.035 to 0.090 m).
- `gravity_prior_info` with the odometry's own attitude: it holds the odometry's tilt error in place.
  bodleian-library-02 went from 0.172 to 0.372 m.
- Estimating the rotation between LiDAR and IMU, or a slowly changing one, beside the rest: better on some sequences and
  worse on others.

## Using it

```bash
python3 -m lidarslam map <log> --odometry-params <file> --backend-params <file> --out <dir> \
  -p imu_smoothing:=true
```

`map` and `live` take the IMU and its place on the robot from the odometry parameters. For `backend` and
`graph_slam_offline_runner` the input must hold the IMU topic as well: `map --backend-input` records it when
`imu_smoothing` is on, `record_backend_input.sh` does not.

| Parameter | Default | Meaning |
|---|---|---|
| `imu_smoothing` | `false` | Solve the odometry with the IMU before the final pose graph |
| `offline_imu_topic` | `/imu` | The IMU topic of the backend input (`backend`, `graph_slam_offline_runner`) |
| `extrinsic_imu2base_quat_xyzw_xyz` | identity | Where the IMU is on the base, `[qx, qy, qz, qw, x, y, z]` |
| `imu_smoothing_odometry_rotation_noise` | `0.001` | rad/√s. Larger trusts the IMU's gravity more, smaller the odometry's attitude |
| `imu_smoothing_odometry_translation_noise` | `0.01` | m/√s |
| `imu_smoothing_gyro_noise` | `0.003` | rad/√s, with vibration, far above a data sheet's value |
| `imu_smoothing_accel_noise` | `0.1` | m/s/√s, likewise |

## Limits

- The settings were chosen on four sequences of one dataset and one sensor. Of the three recordings not used for that,
  two have loops.
- The ROS 2 runner was changed only through the shared pipeline, and was neither built nor run here.
- Wheel slip, long still periods and recordings longer than ten minutes were not tested.
- A `live` session writes its final map level, so its map can be tilted against the poses it gave while driving, by as
  much as the odometry frame was off.

Results and settings: `bench_report/data/imu_smoothing_2026-12-31/`. The datasets are not included.
