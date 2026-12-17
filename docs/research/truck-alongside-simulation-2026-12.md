# A truck beside the robot: a failure scenario in simulation (2026-12)

## Finding

A large vehicle next to the robot can drag LiDAR odometry along with it. This was reproduced in
simulation, using RobotNativeEngine's Livox Mid-360 model, with RKO-LIO (walking preset) and
graph_based_slam.

- **The setup.** A truck (12 x 2.5 x 3.4 m) comes up from behind at 1.8 m/s, stays 1.5 m to
  the right of the robot at the robot's speed (1 m/s), and then pulls away.
- **What happens.** The odometry loses 3.5 m of an 86 m straight drive, and a truck that only
  overtakes costs 2.1 m. Without a truck it loses 0.01 m. These are with RKO-LIO's current
  default, the centred voxel sampler; with the sampler used before (as in the sections below
  up to [Inside RKO-LIO](#inside-rko-lio)) the truck alongside cost 2.6 m and the overtaking one
  0.14 m. See [With the centred voxel sampler](#with-the-centred-voxel-sampler).
- **When it happens.** The loss happens while the truck closes in (8–12 s), as its share of the
  scan rises from 10 % to 60 %. While the truck keeps pace with the robot, the error does not
  grow.
- **Not caught.** The existing checks do not catch it. The odometry health gate is off by
  default. Its limits are on implied speed, acceleration and turn rate, and its IMU comparison is
  on rotation only; the slip here is a slower pure translation.
- **Two candidate detectors.**
  - *Velocity change against the accelerometer.* It separates the slip cleanly in simulation.
    On real data (HILTI exp07, GEODE `tunnel4_gamma`) it raises 6–12 % false alarms, because the
    accelerometer bias cannot be removed causally well enough.
  - *Sector consistency* (`tools/rne_active_slam_env/sector_consistency.py`). It needs no IMU and
    raises no false alarm on four real runs (8000 scans). It fires on the two moving trucks and
    not on the parked one. It warns early in the slip, not during its bulk.
  - The sector check now also runs inside RKO-LIO (the fork's `point_to_plane_diagnostics`,
    rko_lio PR #53), and the Python odometry output carries it as `sector_disagreement`. With
    the centred sampler both trucks read 0.18–0.20 m and three real runs at most 0.083 m; the
    health check's warnings cover both slips. See [Inside RKO-LIO](#inside-rko-lio).
  - The sector check is now a health check: `slam_health_monitor` raises
    `HEALTH_SECTOR_DISAGREEMENT` at a 1 s median of 0.12 m
    ([failure detection](../failure-detection.md#moving-objects-sector-consistency)). The
    accelerometer check is not.

## The simulator: moving boxes

`tools/rne_active_slam_env` (the closed-loop environment of the active SLAM work) gains
`movers`: boxes that follow keyframed `(dx, dy)` offsets over time.

- **Timed per ray.** RNE's ray query carries no time. The time of each ray is recovered from
  where its origin lies between the sensor's positions at the frame's start and end. Each ray
  therefore sees a mover where it is at that ray's own emission time, so a fast mover is drawn
  with its motion during the frame.
- **Tested.** A slab moving away at 5 m/s is seen, point by point, at `y = 3 + 5 t` for each
  point's own time, within 0.1 m (`a_mover_is_seen_where_it_is_at_each_rays_time`). Placing the
  movers at the frame's middle time instead would put points up to 0.25 m off, and that test
  would fail.
- **Scope.** The robot does not collide with movers; a scenario keeps them clear of it.

## The scenario

`tools/rne_active_slam_env/run_truck_scenario.py` drives the robot straight along a street at
1 m/s for 90 s. The street has facades 7 m to the left and 9 m to the right, door frames every
4 m and posts every 15 m. The script feeds every frame to `lidarslam.live.Session` and compares
each live odometry pose with the ground truth at that pose's own stamp.

Measured with the sampler RKO-LIO used before rko_lio PR #52; the centred sampler's numbers
are in [With the centred voxel sampler](#with-the-centred-voxel-sampler).

| scenario | what the truck does | along-track error at the end | largest |
|---|---|---:|---:|
| `none` | no truck (the control) | −0.06 m | 0.07 m |
| `parked` | parked beside the street | −0.04 m | 0.05 m |
| `overtake` | passes at 2 m/s | −0.14 m | 0.20 m |
| `alongside` | comes up at 1.8 m/s, stays beside for 30 s, pulls away | **−2.64 m** | 2.70 m |

- **Across the street.** The error stays below 0.11 m in every scenario.
- **The truck's share of the scan.** It peaks at 64 % in each truck scenario. A parked truck is
  just another static surface. The truck that hurts is the one that moves relative to the street
  while it fills the scan.
- **Deterministic.** Two runs of `alongside` give byte-identical `frames.csv`.

## A candidate detector: velocity change against the accelerometer

A constant-velocity slip leaves no mark on the accelerometer. The odometry's velocity drops,
while the IMU reports no deceleration.

- **The check.** Over a window `W`, compare the change in odometry velocity with the integral of
  the accelerometer, rotated into the world with the odometry's orientation and with gravity
  removed. Both velocities are averaged over the same span.
- **Simulation** (window 2 s, span 1 s):

  | scenario | largest mismatch |
  |---|---:|
  | `none` | 0.10 m/s |
  | `parked` | 0.12 m/s |
  | `overtake` | 0.11 m/s |
  | `alongside` | **0.66 m/s** |

  At a 0.3 m/s threshold it fires at 8.4 s, as the slip starts, and nowhere in the other runs.
- **Real data.** RKO-LIO with the point-to-plane diagnostics, the cached runs of the
  [covariance note](rko-lio-covariance-degeneracy-confound-2026-12.md). The accelerometer bias is
  removed with the mean residual of the preceding 10 s.

  | | median | 99 % | windows above 0.5 m/s |
  |---|---:|---:|---:|
  | HILTI exp07 (handheld) | 0.19 m/s | 1.97 m/s | 12 % |
  | GEODE `tunnel4_gamma` (UGV, Livox IMU) | 0.08 m/s | 1.12 m/s | 5.8 % |

- **Where it fires falsely.** On `tunnel4_gamma` the large values come in turns. The median yaw
  rate is 7.7 °/s where the mismatch exceeds 0.5 m/s, against 1.3 °/s elsewhere. Below 5 °/s,
  1.8 % of windows exceed 0.5 m/s.
- **Mostly the IMU side.** The odometry's real error in the worst span (115–130 s) is about
  0.06 m/s against the ground truth, far below the mismatch of more than 1 m/s there.
- **Ruled out.** A time offset between IMU and odometry: shifting the IMU by the best-fitting
  ±60 ms does not change the tails.
- **Status.** The check is not added to `slam_health_monitor.hpp`. First the turn-related error
  has to be explained; candidates are the orientation used to remove gravity and the lever arm
  between the IMU and the pose's origin. The simulator's IMU has no accelerometer bias and the
  robot stays level, so the simulation does not show this.

## A second candidate: sector consistency

A truck that pulls the registration one way while the street pulls it another leaves a conflict
inside each scan. `tools/rne_active_slam_env/sector_consistency.py` measures it from an odometry
cache. `run_truck_scenario.py` now also writes `odometry.npz`, the format of the degeneracy demo.

- **Local map.** The previous 10 deskewed scans, placed with the estimated poses. Planar points
  get a normal.
- **Sectors.** The scan is split into 4 azimuth sectors. They have equal angles when the scan
  covers more than 270°, else equal point counts, as for a forward-looking Livox Avia.
- **Corrections.** For each sector, a point-to-plane translation correction against the map, and
  the same for the rest of the scan.
- **Disagreement.** The difference between the two corrections, in metres, along the directions
  that their combined information `A = (H_s^-1 + H_r^-1)^-1` observes. Kept are eigenvalues of at
  least 2 % of the largest.
- **Why 2 %.** The first version weighted all directions by `A`. Along a corridor's axis neither
  side has information, and the difference there is amplified noise: exp07's 1 s median reached
  0.10 m. Restricting to observed directions removes that.
- **Why not 10 %.** A cut at 10 % also removes the truck: the street's door frames give little
  information along the street, so the conflict lies in a weakly observed direction.
- **Per scan, then per second.** Each scan takes the largest sector value, and the check reads
  the median over 1 s.

| run | scans | 1 s median, largest | time above 0.12 m |
|---|---:|---:|---:|
| sim `none` | 869 | 0.015 m | 0 % |
| sim `parked` | 869 | 0.014 m | 0 % |
| sim `overtake` | 869 | **0.181 m** | 26 % |
| sim `alongside` | 869 | **0.225 m** | 17 % |
| HILTI exp01 | 2246 | 0.046 m | 0 % |
| HILTI exp07 (corridor) | 1291 | 0.084 m | 0 % |
| GEODE `tunnel4_beta` (Ouster) | 2287 | 0.037 m | 0 % |
| GEODE `tunnel4_gamma` (Livox Avia) | 2207 | 0.061 m | 0 % |

- **What it detects.** "A moving object pulls the registration": both moving trucks, not the
  parked one. It does not measure the error. The overtaking truck fires for 26 % of the run
  but costs only 0.14 m.
- **When it fires in `alongside`.**
  - 3.0–9.2 s, while the truck closes in from behind. The error is 0.37 m at 6 s and 0.9 m at
    9 s.
  - Not during the bulk of the slip (9–12 s, to 2.6 m). By then the estimate follows the truck,
    and the street, which gives little information along itself, no longer contradicts it.
  - Again at 53.7–64.3 s, as the truck pulls away.

  It is an early warning, not a measure of the slip.
- **Margin.** A threshold of 0.12 m leaves a factor of 1.4 above exp07's largest value and is
  below both trucks'. The cut and the threshold were chosen on these same runs, so the margin is
  optimistic.
- **Cost.** A few tenths of a second a scan in this Python prototype (local map, normals, nearest
  neighbours). In the frontend it would reuse the correspondences that
  `point_to_plane_diagnostics` already computes, and only add four 3x3 accumulations per scan.

## Inside RKO-LIO

The fork's `point_to_plane_diagnostics` (rko_lio PR #53, pinned in `Thirdparty/rko_lio`) now keeps per-sector sums next to the point-to-plane Hessian it already
computes, and reports the scan's largest sector disagreement. `OdometryDriver.take_outputs` gives it
as `sector_disagreement` (NaN with the diagnostics off). It is diagnostic only: the four scenarios'
trajectories are the same with it on.

The first version read about half of the prototype's value on the trucks (0.10 m on `alongside`,
0.08 m on `overtake`), too close to the real runs to set a threshold. Two suspects were wrong:

- *The correspondence gate.* The Mid-360 walking preset's ICP gate is 0.25 m. The sector sums now
  have their own, `sector_consistency_max_correspondence_distance` (default 0.5 m), and points the
  3x3x3 voxel search leaves farther than a voxel get the widened search, which a 0.5 m gate on
  0.25 m voxels needs. Neither changed the values by more than 0.01 m. They are kept: they match
  the prototype, and the second is needed for the first to take effect.
- *The map's length.* The prototype with a 100-scan local map instead of 10 reads the same.

The cause was the normals. An offline emulation of RKO-LIO's map (0.25 m voxels, the first 20
points of each voxel, all history) reads 0.101 m on `alongside` with the voxels' normals, the
built-in value, and 0.186 m with normals fitted to the 10 nearest map points, as the prototype
does. A voxel's normal stays that of its first points once the voxel is full, and on a moving
object's trail those are the wrong ones. The sector sums now use `VoxelHashMap::local_normal`
(10 nearest points in the 3x3x3 voxels, planarity (mid - smallest) / largest at least 0.5); the
Hessian keeps the voxels' normals.

| run | scans | 1 s median, largest | time above 0.12 m |
|---|---:|---:|---:|
| sim `none` | 898 | 0.021 m | 0 % |
| sim `parked` | 898 | 0.017 m | 0 % |
| sim `overtake` | 898 | **0.179 m** | 4.9 % |
| sim `alongside` | 898 | **0.182 m** | 9.2 % |
| HILTI exp01 | 2275 | 0.031 m | 0 % |
| HILTI exp07 (corridor) | 1320 | 0.077 m | 0 % |
| GEODE `tunnel4_gamma` (Livox Avia) | 2236 | 0.044 m | 0 % |

- **When it fires in `alongside`.** 1.3–8.8 s, while the truck closes in (error 0.37 m at 6 s,
  0.53 m at 8 s), and again at 53.9–59.0 s as it pulls away. As with the prototype, not during
  the bulk of the slip (9–12 s).
- **Margin.** A threshold of 0.12 m is 1.6 times exp07's largest value and below both trucks'. The
  normals and the threshold were chosen on these runs.
- **Not rerun.** GEODE `tunnel4_beta` (its bag was deleted after the earlier check).
- **Cost.** RKO-LIO's ICP stage (which includes the diagnostics) took 28.8 ms a scan on average
  against 20.6 ms with the voxel normals, measured with seven runs sharing four cores.

## With the centred voxel sampler

rko_lio PR #52 made a centred voxel sampler the default (`centered_voxel_downsample`: the point
nearest each voxel's centre is kept, whatever the input order). Everything above was measured
before it. Rerun on lidar_slam after the merge of `develop` (RKO-LIO at db6ccca, which has
both #52 and #53), same commands, walking preset unchanged:

| scenario | along-track error at the end, before → now | largest, now |
|---|---:|---:|
| `none` | −0.06 → −0.01 m | 0.03 m |
| `parked` | −0.04 → −0.02 m | 0.03 m |
| `overtake` | −0.14 → **−2.13 m** | 2.18 m |
| `alongside` | −2.64 → **−3.54 m** | 3.59 m |

- **The sampler is the cause.** The same runs with only `centered_voxel_downsample: false` added
  to the preset give back −0.06, −0.14 and −2.64 m and the earlier sector values to 0.001 m.
- **Overtaking now hurts.** The slip comes at 36–50 s, after the truck has passed and while it
  pulls away ahead, at 2–14 % of the scan. Its rear face is then the scan's strongest along-street
  constraint. `alongside` slips at 6–13 s, as before while the truck closes in, and further.
- **Street without a truck.** Better: −0.01 m against −0.06 m.

The sector check with the centred sampler:

| run | scans | 1 s median, largest (before) | time above 0.12 m |
|---|---:|---:|---:|
| sim `none` | 898 | 0.028 m (0.021) | 0 % |
| sim `parked` | 898 | 0.018 m (0.017) | 0 % |
| sim `overtake` | 898 | **0.181 m** (0.179) | 8.2 % |
| sim `alongside` | 898 | **0.199 m** (0.182) | 4.1 % |
| HILTI exp01 | 2275 | 0.034 m (0.031) | 0 % |
| HILTI exp07 (corridor) | 1320 | 0.083 m (0.077) | 0 % |
| GEODE `tunnel4_gamma` (Livox Avia) | 2236 | 0.046 m (0.044) | 0 % |

Through `SectorConsistencyMonitor` (1 s median, 0.12 m, the default hold):

- `alongside` warns 4.0–13.3 s and 53.7–63.7 s: the first span covers the whole slip (6–13 s).
- `overtake` warns 18.8–25.6 s and 33.6–54.7 s: the second covers the whole slip (36–50 s).
- `none`, `parked`, exp01, exp07 and `tunnel4_gamma` never warn.
- **Margin.** 0.12 m is 1.45 times exp07's largest value (1.6 before). The threshold is kept.

## Leaving the disagreeing sector out

The fork's `sector_reject_disagreement` (branch `claude/sector-downweight`, pinned in
`Thirdparty/rko_lio`; default 0, off) acts on the check:

- **The check.** After each registration, the sector consistency of the scan registered with all
  its keypoints, as `point_to_plane_diagnostics` computes it. It is always made on that
  registration, so leaving a sector out does not hide the disagreement that caused it.
- **The trigger.** The median over the last `sector_reject_window_sec` (1 s) reaches the value
  (0.12 m here, the health check's threshold). The sector left out is the one the scans above it
  in that window name most often. It stays out for `sector_reject_hold_sec` (2 s) after.
- **The remedy.** A scan with a sector held out is registered again without it, from the same
  initial guess, and that sector's points stay out of the map update, so the truck leaves no
  trail. `rejected_sectors` in each odometry output (bit s for sector s) and `vector.z` of
  `rko_lio/sector_consistency` say which.

| scenario | along-track error at the end, off → on | largest, on | scans with a sector out |
|---|---:|---:|---:|
| `none` | −0.01 → −0.01 m | 0.03 m | 0 |
| `parked` | −0.02 → −0.02 m | 0.03 m | 0 |
| `overtake` | −2.13 → **−0.11 m** | 0.39 m | 98 (18.8–44.6 s) |
| `alongside` | −3.54 → **−0.52 m** | 0.62 m | 144 (4.0–61.1 s) |

- **Real runs unchanged.** HILTI exp01, exp07 and GEODE `tunnel4_gamma` give byte-identical poses
  with it on: no 1 s median reaches 0.12 m.
- **Why the median.** A first version triggered on single scans. It brought the trucks to −0.08 m
  (`overtake`) and −0.06 m (`alongside`), but exp07's corridor has 12 single scans above 0.12 m,
  and dropping a sector there removed constraints the corridor needed: APE at its six
  checkpoints went from 0.29 to 0.74 m. The 1 s median of exp07 peaks at 0.083 m; a 0.5 s median
  would reach 0.122 m and a 0.7 s one 0.117 m, so the window stays at 1 s.
- **What is left.** The median's delay lets `alongside` lose 0.5 m before the sector goes out.
- **Sectors.** On `alongside`: behind at 4.0–6.4 and 7.4–9.6 s (the truck coming up), right at
  11.3–13.7 s (beside), and right, at times with the front, at 53.8–61.2 s (pulling away). On
  `overtake`: right at 18.8–21.4 and 33.6–36.1 s, front at 37.2–39.3 and 42.1–44.7 s. The gaps
  between holds (6.4–7.4 and 9.6–11.3 s on `alongside`) are where its remaining loss builds up.
- **Cost.** Every scan with the option on pays the check (the point-to-plane sums); a scan with a
  sector out pays a second ICP.

## Not done

- A real recording of a vehicle beside the robot. The scenario's numbers are from simulation
  only.
- Other geometries: a truck on the left, a smaller gap, a bus that stops, several vehicles.
- Removing dynamic points before registration, the usual remedy, is not tried here; leaving the
  whole sector out (above) is the coarse version.
- `sector_reject_disagreement` on a recording of a real vehicle alongside, and a trigger with
  less delay than the 1 s median that still ignores a corridor's single scans.
- The health check has not run on a recording of a real vehicle alongside.

## Reproduce

```bash
cargo build --release --manifest-path tools/rne_active_slam_env/Cargo.toml
cargo test --release --manifest-path tools/rne_active_slam_env/Cargo.toml
for s in none parked overtake alongside; do
  python3 tools/rne_active_slam_env/run_truck_scenario.py --scenario $s --out /tmp/truck_$s
done
```

Each run takes about 35 s on 4 cores. It writes `frames.csv` (each live pose with the truth at its
stamp and the truck's share of the scan), `imu.npz`, `odometry.npz`, `metrics.json` and
`errors.png`. The sector check then reads `odometry.npz`; on the real runs, it reads the caches
of the [covariance note](rko-lio-covariance-degeneracy-confound-2026-12.md):

```bash
python3 tools/rne_active_slam_env/sector_consistency.py /tmp/truck_alongside/odometry.npz \
  /tmp/truck_alongside/sector_consistency.csv
```

The check inside RKO-LIO (rebuild `core/`, `pip install ./core`, after updating the submodule):

```bash
python3 tools/rne_active_slam_env/run_truck_scenario.py --scenario alongside --sector-check \
  --out /tmp/truck_alongside_rko   # writes sector.csv
```

On a recording, run the odometry with `point_to_plane_diagnostics: true` and read
`sector_disagreement` from each output of `lidarslam.odometry.drive`.

With the sector left out (`sector.csv` then also has `rejected_sectors`):

```bash
python3 tools/rne_active_slam_env/run_truck_scenario.py --scenario alongside --sector-check \
  --sector-reject 0.12 --out /tmp/truck_alongside_reject
```
