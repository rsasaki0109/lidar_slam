# Closed-loop active SLAM environment (RobotNativeEngine)

The simulation side of the active SLAM evaluation (`docs/roadmap/active-slam-2026-11.md`, P5):
a robot explores a world while lidar_slam chooses where it goes next.

- `src/main.rs` (`rne_active_slam_env`): a kinematic differential-drive robot with
  [RobotNativeEngine](https://github.com/rsasaki0109/RobotNativeEngine)'s Livox Mid-360 model
  (its scan pattern, range noise and per-return emission times; MIT OR Apache-2.0, pinned by
  commit in `Cargo.toml`) and an IMU, in a static world of boxes. One request on stdin advances
  one 0.1 s LiDAR frame; the reply on stdout is the frame's points and IMU samples in the
  `livox_ros_driver2` layout (sensor frame, per-point absolute timestamps, acceleration in g) and
  the ground-truth pose. Lockstep: the simulation never runs ahead of the SLAM, so a run is
  deterministic.
- `run_closed_loop.py`: the loop. It feeds the frames to `lidarslam.live.Session` (RKO-LIO and
  graph_based_slam, ROS-free), asks the backend for the next goal and its path
  (`Session.decide_exploration`, `active_exploration.hpp`), and drives there with a pure-pursuit
  controller on the SLAM's own pose. The ground truth is used for the metrics only: floor
  coverage, distance, live position error.

- `run_truck_scenario.py`: a failure scenario. The robot drives down a street while a truck
  (a `movers` box in the world file, timed per ray) comes up from behind and drives beside it.
  It compares the live odometry with the truth and writes the run's `odometry.npz`;
  `sector_consistency.py` measures, per scan, how much the scan's sectors disagree about the
  pose (an IMU-free check for a moving object that drags the registration). With
  `--sector-check` the run also records RKO-LIO's own version of that check (`sector.csv`), and
  `--sector-reject 0.12` lets RKO-LIO leave the sector that disagrees out of registration. See
  `docs/research/truck-alongside-simulation-2026-12.md`.

This is a prototype kept here while it settles; the simulator part belongs in
RobotNativeEngine.

```bash
cargo build --release --manifest-path tools/rne_active_slam_env/Cargo.toml
python3 tools/rne_active_slam_env/run_closed_loop.py --world ring --policy nearest_frontier \
  --out /tmp/ring_nearest
python3 tools/rne_active_slam_env/run_closed_loop.py --world ring --policy active \
  --revisit-trigger-sigma 1.5 --revisit-release-sigma 0.5 --out /tmp/ring_active
```

Needs the `lidarslam` package built from this tree (`pip install ./core`).

Checks of the simulated data (see the roadmap): a frame's points, moved to the world with the
true pose at each point's own time, all land on the world's surfaces; with one pose for the
whole frame (no deskew) 80-88 % do while turning at 0.8 rad/s. On these scans RKO-LIO's car and
handheld-outdoor presets slide 1-2 m along a corridor when the robot stops and turns in place;
the indoor (walking) preset does not, so it is the default here.

## Exploring a 3D Gaussian Splatting scene

`splat_world.py` turns a Gaussian-splat scene (an RNE `*.rne.splat.toml` manifest) into a world
for the simulator: opaque splats at wall height become a shell of boxes (they only stop the
robot), floor splats the free area, and the world's `splat` section points the simulated Mid-360
at the Gaussians themselves (`src/splat.rs`, an RNE `LidarRaycaster`). Each ray walks a grid of
the Gaussians' 3-sigma boxes; a Gaussian takes alpha = opacity * exp(-m^2 / 2) of what is left,
m the ray's Mahalanobis distance at its closest approach, as 3DGS composites colour, and the
return is where the transmittance falls below 0.5. The scan therefore sees what the capture holds:
chairs, table legs, door frames, the fireplace (about 0.15 s per frame for 0.53 M Gaussians on
one core; `--box-lidar` keeps the box proxy instead).

`render_splat_run.py` renders the run photoreal from the splats (`rne_splat_render`, RNE's
renderer; on a machine without a GPU it runs on Mesa's lavapipe) with the returns, a few laser
rays, the path and the scans so far drawn over it. With `--robot`, RNE spawns a robot asset and
renders its CAD meshes in the scene (depth-composited with the splats), with a mast and a Mid-360
at the simulator's sensor height; RNE's LeKiwi (`assets/robots/lekiwi.rne.robot.toml`, its
front at `--robot-yaw-offset -1.5708`) is used below.

```bash
cargo build --release --manifest-path tools/rne_active_slam_env/Cargo.toml --bin rne_splat_render
python3 tools/rne_active_slam_env/splat_world.py SCENE.rne.splat.toml --out /tmp/world.json
python3 tools/rne_active_slam_env/run_closed_loop.py --world-file /tmp/world.json --world ring \
  --policy frontier_info --speed 0.4 --inflation-radius 0.45 --out /tmp/splat_run \
  --rko-param tools/rne_active_slam_env/rko_lio_mid360_walking_translation_prior.yaml
python3 tools/rne_active_slam_env/render_splat_run.py /tmp/splat_run \
  --manifest SCENE.rne.splat.toml --out /tmp/splat_run.gif \
  --robot RNE/assets/robots/lekiwi.rne.robot.toml --robot-yaw-offset -1.5708
```

`ros/lidarslam/images/active_exploration_3dgs_drjohnson.{gif,mp4}`: RobotNativeEngine's Dr Johnson
scene, a real indoor capture from the Voxel51 Gaussian Splatting dataset (author Paula Ramos,
Apache-2.0; RNE keeps every fourth Gaussian), the LiDAR on the Gaussians. Exploration done in
16 s, 4.8 m driven, 66 % of the free area seen (81 % in 31 s with the box-proxy LiDAR), no collision, final map error 0.024 m. The splat units are taken as metres.
The robot is RNE's LeKiwi asset, vendored from SIGRobotics-UIUC/LeKiwi (Apache-2.0).

![LiDAR active SLAM in the Dr Johnson room](../../ros/lidarslam/images/lidar_active_slam_drjohnson.gif)

`ros/lidarslam/images/lidar_active_slam_drjohnson.gif` shows the same run from the robot's side.
The layout follows RNE's visual active SLAM GIF.

- **Left:** the photoreal 3DGS scene, rendered by RNE from a chase camera, with the last three
  Mid-360 scans drawn over it, coloured by height.
  - The scans are the simulated returns off the Gaussians.
  - The scans and the robot are hidden behind the scene using the splat depth.
  - The robot is a Clearpath Jackal drawn from its URDF:
    `robots/jackal_description/jackal_mid360.urdf`, with the upstream meshes, BSD-3-Clause,
    see its `PROVENANCE.md`.
  - The Mid-360 sits on a tower at the simulator's 0.5 m sensor height.
  - The wheels turn with the commanded motion.
  - `urdf_points.py` computes the forward kinematics and samples the meshes as shaded points.
  - Without `--splat-manifest`, the panel shows the last second of returns on a dark floor
    grid, with the ceiling cut away.
  - `--robot go2` draws a Unitree Go2 instead (RNE's `go2_description`), and `--robot marker`
    draws a disc.
- **Right:** the explorer's grid as the robot holds it, with:
  - frontiers in orange, the chosen goal in pink and the path in yellow;
  - the scans accumulated at the estimated poses in cyan;
  - this frame's returns in bright cyan.

To make it, add `--dump DIR` to the `run_closed_loop.py` command above, then run:

```bash
python3 tools/rne_active_slam_env/lidar_active_slam_gif.py DIR out.gif --mp4 out.mp4 \
  --splat-manifest SCENE.rne.splat.toml --run RUN_DIR
```

`ros/lidarslam/images/lidar_active_slam_drjohnson.mp4` (1920x720) is the full-colour version. The
GIF next to it is a 640x240 copy made from the MP4 with ffmpeg (palettegen), to stay small.

## Outdoors: a PLATEAU town

![LiDAR active SLAM in a PLATEAU town](../../ros/lidarslam/images/lidar_active_slam_plateau_tsukuba.gif)

`ros/lidarslam/images/lidar_active_slam_plateau_tsukuba.{mp4,gif}` shows the same robot exploring a
200 m x 200 m residential block of Tsukuba. The block comes from Project PLATEAU's 3D city model:
- buildings: LOD1, with a wall and a roof colour per building;
- roads: from PLATEAU's road data, as asphalt, with the yards as grass and gravel.

`plateau_splat.py` samples it into 1.3 M flat Gaussians. The simulated Mid-360 hits those, and RNE
renders them. Results:
- 600 s, 452 m driven;
- final map error 2.7 cm (6.4 cm from the odometry alone);
- live error at most 19 cm;
- one collision.

The PLATEAU data is not committed; download it first:

```bash
# CityGML of Tsukuba (2023): www.geospatial.jp/ckan/dataset/plateau-08220-tsukuba-shi-2023
python3 tools/rne_active_slam_env/plateau_splat.py udx/bldg/54400098_bldg_6697_op.gml \
  --tran udx/tran/54400098_tran_6697_op.gml --window 40 240 480 680 --spacing 0.2 \
  --ground-spacing 0.35 --out /tmp/town
python3 tools/rne_active_slam_env/splat_world.py /tmp/town/plateau_city.rne.splat.toml \
  --out /tmp/town/world.json --floor-fill 4 --wall-min 1
# run_closed_loop.py --world-file /tmp/town/world.json ... --dump DIR, then:
python3 tools/rne_active_slam_env/lidar_active_slam_gif.py DIR town.gif \
  --splat-manifest /tmp/town/plateau_city.rne.splat.toml --run RUN_DIR --every 10 \
  --cam 4.5 2.5 15 --height-max 8 --accumulate 10 --mp4 town.mp4
```

Source: 3D city model, Project PLATEAU, Ministry of Land, Infrastructure, Transport and Tourism
(国土交通省), Tsukuba (つくば市) 2023, used under the PLATEAU site policy
(https://www.mlit.go.jp/plateau/site-policy/). The run's start was moved onto the main road.
