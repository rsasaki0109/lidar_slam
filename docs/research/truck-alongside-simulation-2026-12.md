# A truck beside the robot: a failure scenario in simulation (2026-12)

## Finding

A large vehicle next to the robot can drag LiDAR odometry along with it. This was reproduced in
simulation, using RobotNativeEngine's Livox Mid-360 model, with RKO-LIO (walking preset) and
graph_based_slam.

- **The setup.** A truck (12 x 2.5 x 3.4 m) comes up from behind at 1.8 m/s, stays 1.5 m to
  the right of the robot at the robot's speed (1 m/s), and then pulls away.
- **What happens.** The odometry loses 2.6 m of an 86 m straight drive. Without the truck it
  loses 0.06 m.
- **When it happens.** The loss happens while the truck closes in (8–12 s), as its share of the
  scan rises from 10 % to 60 %. While the truck keeps pace with the robot, the error does not
  grow.
- **Not caught.** The existing checks do not catch it. The odometry health gate is off by
  default. Its limits are on implied speed, acceleration and turn rate, and its IMU comparison is
  on rotation only; the slip here is a slower pure translation.
- **A candidate detector.** Comparing the odometry's change in velocity with the
  accelerometer's separates the slip cleanly in simulation. On real data (HILTI exp07, GEODE
  `tunnel4_gamma`) it raises 6–12 % false alarms, mostly in turns. It is therefore not added to
  the health checks yet.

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

## Not done

- A real recording of a vehicle beside the robot. The scenario's numbers are from simulation
  only.
- Other geometries: a truck on the left, a smaller gap, a bus that stops, several vehicles.
- Removing dynamic points before registration, the usual remedy, is not tried here.

## Reproduce

```bash
cargo build --release --manifest-path tools/rne_active_slam_env/Cargo.toml
cargo test --release --manifest-path tools/rne_active_slam_env/Cargo.toml
for s in none parked overtake alongside; do
  python3 tools/rne_active_slam_env/run_truck_scenario.py --scenario $s --out /tmp/truck_$s
done
```

Each run takes about 35 s on 4 cores. It writes `frames.csv` (each live pose with the truth at its
stamp and the truck's share of the scan), `imu.npz`, `metrics.json` and `errors.png`.
