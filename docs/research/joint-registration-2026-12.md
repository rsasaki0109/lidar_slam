# Registering all overlapping submaps together (2026-12)

## Finding

A pose graph keeps one relative pose per accepted loop. GLIM instead minimizes the registration error of every pair of
overlapping submaps over the whole map. `joint_registration` (off by default) does that here, inside the existing pose
graph, after the loop search.

- **It closes revisits that no loop was accepted for.** In 50 fresh simulated drives it was never worse than the odometry,
  and the median ATE fell in all five families, from 0.07-0.22 to 0.02-0.15 m. On two real recordings, run without any
  loop edge, the ATE fell from 0.152 to 0.056 m and from 0.790 to 0.196 m.
- **It is not an improvement on good loops.** On the same two recordings the present loop search alone was better, 0.035
  and 0.172 m. The criterion set beforehand, no real sequence worse than the loops by more than 10 % or 1 cm, is
  **not met**. That is why it stays off by default.
- **Against GLIM's own global mapping** it is better on three of four real sequences that were not used for tuning, and
  worse on one (0.068 against 0.038 m).
- **The elevation offset, added here, is unproven.** It removed most of the error on the development sequence, helped on
  one fresh sequence and hurt on two.

## Real recordings

Oxford Spires (handheld Hesai QT64, dense ground truth), ATE RMSE after SE(3) alignment, in metres, one run each:

| Sequence | Length | odometry | loops (present) | loops + joint | joint, no loops | joint without elevation | GLIM odometry | GLIM |
|---|---|---|---|---|---|---|---|---|
| keble-college-05 (development) | 706 m | 0.052 | **0.050** | 0.054 | - | - | 0.406 | 0.162 |
| christ-church-03 | 266 m | 0.028 | **0.027** | **0.027** | 0.028 | **0.027** | 0.061 | 0.061 |
| bodleian-library-02 | 689 m | 0.790 | 0.172 | 0.195 | 0.196 | **0.168** | 0.683 | 1.306 |
| blenheim-palace-05 | 386 m | 0.152 | **0.035** | 0.056 | 0.056 | 0.072 | 0.361 | 0.253 |
| observatory-quarter-01 | 397 m | 0.126 | 0.124 | 0.068 | 0.068 | 0.048 | 0.159 | **0.038** |

On christ-church-03 the clouds did not fit better afterwards, so the poses were left as they were (`no_improvement`).

GLIM is v1.2.2 with CPU odometry, CPU submapping and the matching-cost global mapping. It ran with its default
settings, the same scans, IMU samples and extrinsic, through a small driver without ROS. Nobody tuned it for this
sensor, while this repository's odometry settings had been chosen partly on keble-college-05. Time and memory are not
compared: the runs shared the machine.

## Simulation

`tools/low_overlap_loop_bench`, seeds 300-309, median ATE in metres (worst drive in brackets):

| Family | odometry | loops (present) | loops + joint | low-overlap loops | low-overlap loops + joint |
|---|---|---|---|---|---|
| crossing | 0.194 (0.49) | 0.194 (0.49) | 0.148 (0.36) | 0.088 (0.39) | **0.059** (0.36) |
| backside | 0.151 (0.42) | 0.151 (0.42) | 0.032 (0.23) | 0.108 (0.34) | **0.030** (0.15) |
| retrace | 0.186 (0.26) | 0.103 (0.26) | **0.081** (0.23) | 0.108 (0.27) | **0.081** (0.23) |
| aisles | 0.069 (0.23) | 0.069 (0.23) | **0.021** (0.19) | 0.069 (0.23) | **0.021** (0.19) |
| aisles_long | 0.219 (0.56) | 0.137 (0.34) | **0.024** (0.05) | 0.107 (0.74) | **0.024** (0.71) |

Two drives through look-alike aisles had a wrong loop. One was pulled right (0.34 to 0.04 m), the other was not (0.74
to 0.71 m): the method starts from the loops' poses and does not question them.

## How it works

`core/include/graph_based_slam/joint_registration.hpp`.

- Submaps at least 15 m of travel and at most 30 m apart are paired where at least 15 % of the later one's points fall on
  surfaces of the earlier one. Each keeps its four best pairs.
- A pair's cost is voxelized GICP. Linearized at the current poses it is a quadratic in the relative pose, that is, a
  pose graph edge with the Hessian as its information. The odometry, loop, GNSS and gravity constraints stay.
- After each solve the clouds are linearized again, with cells of 2, 1 and 0.5 m.
- Normals are turned towards the sensor, so the two sides of a wall are never matched.
- If the clouds do not fit at least 0.1 % better at the end, the input poses are kept.
- The result does not depend on the number of threads.

The idea of minimizing the registration errors over the whole map is GLIM's (Koide et al., RA-L 2021); the
implementation is independent.

### The bowl

On the development sequence the first version made the map worse, 0.050 to 0.086 m. The error had the shape of a bowl,
high at the edges, and GLIM's had the same shape at twice the size. Beams that read slightly too high turn flat ground
into a shallow cone, and cones matched side by side tilt the poses against each other. So one elevation offset of the
LiDAR is estimated together with the poses. It came out at 0.12 deg, and the error at 0.051 m, without any ground truth.

On the fresh sequences the estimates ranged from 0.10 to 0.22 deg although the LiDAR is the same. So it also absorbs
something that is not the beams, which fits its mixed result. Do not copy the value into the odometry's
`lidar_elevation_offset_deg` without checking it (`scripts/calibrate_lidar_elevation.py`).

## Using it

```bash
python3 -m lidarslam map <log> --odometry-params <file> --backend-params <file> --out <dir> \
  -p joint_registration:=true
```

or `joint_registration: true` for `graph_slam_offline_runner`. For the pose while driving there is
[`live_joint_registration`](live-joint-registration-2026-12.md); the final map does not change with that. The result is in
`joint_registration_report.yaml`. Try it when the map shows a double wall although no loop was found there, and compare
the maps; where the loops are good, leave it off.

`joint_registration_estimate_elevation: false` turns the offset off. The other parameters (`joint_registration_` followed
by `information_scale`, `min_overlap`, `min_travel`, `max_distance`, `max_pairs`, `voxel_sizes`, `target_window`,
`downsample`, `num_threads`) are described at `Config` in the header.

## Limits

- Four fresh real sequences of one dataset and one sensor, run once each.
- The settings were chosen on one real sequence and 30 simulated drives. The weight is a compromise: simulation asks for
  ten times more, the real sequence for less.
- It cannot take out drift larger than the first cells allow (about 2 m), and it does not undo wrong loops.

Plan (written before the fresh runs), results and scripts: `bench_report/data/joint_registration_2026-12-31/`. The
dataset (CC BY-NC-SA 4.0) and its ground truth are not included.
