# lidarslam_lifelong

Opt-in ROS 2 node that maps on top of an earlier run's map, next to a navigation stack such as
Nav2. It wraps the Python `lidarslam.live.Session` and takes the place of the RKO-LIO and
`graph_based_slam` nodes: do not run them together.

- **First run** (empty store): ordinary mapping. The result becomes the store's first session.
- **Later runs:** the node publishes the stored map as an occupancy grid, finds the robot in it,
  and only then broadcasts `map -> odom`, so Nav2 waits until the pose is known. At the end the run is
  added to the store. A run that was never located is not added.

It needs the `lidarslam` Python package for the Python that ROS 2 uses (v0.14.0 or later, which is not on
PyPI: `pip install ./core` for this checkout).

```bash
ros2 launch lidarslam_lifelong lifelong.launch.py \
  store:=$HOME/maps/site out_dir:=$HOME/runs/monday \
  odometry_params_file:=/path/to/rko_lio.yaml backend_params_file:=/path/to/preset.yaml
```

On a computer with little memory and CPU time add `small_computer:=true` ("Small computers").

`out_dir` receives this run's own files; use a new one for each run. The RKO-LIO file must hold the
sensor extrinsics (`extrinsic_lidar2base_quat_xyzw_xyz`, `extrinsic_imu2base_quat_xyzw_xyz`): the
node does not read them from TF. With `lidar_only: true` in it the node runs without an IMU and needs
only the LiDAR's (`docs/research/lidar-only-odometry-2026-12.md`).

## Where the robot starts

`start` says how a later run finds itself in the stored map. Every candidate is verified against
the stored points before it is used.

| `start` | |
| --- | --- |
| `initial_pose` (default) | waits for `/initialpose` (RViz's "2D Pose Estimate"), within 2 m and 20 degrees. It is refused while the scan fits another place of the map better, such as another corridor that looks alike; the node's log names one such place, not always the right one. A refused pose is tried again at every new submap; send another at any time before the robot is located. |
| `first_submap` | the robot starts within 5 m of where the first run started, e.g. at a dock. Gives up after 10 s; `/initialpose` still works then. |
| `anywhere` | searches the whole map while the robot moves. In simulation it found the place in 1 of 4 runs, so do not depend on it. |

Give the pose while the robot stands: checking it takes 1 to 2 s outdoors on an x86 PC, longer on a
smaller computer, and scans wait meanwhile (more than 50 are dropped).

Make sure of the floor yourself. The comparison with other places does not always tell floors of the same
plan apart: in one real building a quarter of the poses given on the wrong floor still passed, in another 3 %.
It cannot help on a floor that is not in the map yet: there two thirds of the poses given on another floor passed.
Nor can the scan alone: months later the right place can fit worse than another floor does today. So keep one store
per floor, and map a new floor into an empty one. A run added in the wrong place can be taken off again while it is
the latest one, with the node stopped: `python3 -m lidarslam store rollback STORE`.

Choose a start with distinct geometry. In a bare simulated tunnel even a good initial pose was
refused, because the scans do not fix the position along it.

## Interfaces

| | Type | |
| --- | --- | --- |
| `lidar_topic`, `imu_topic` (in) | `sensor_msgs/PointCloud2`, `sensor_msgs/Imu` | parameters, default `/livox/lidar`, `/livox/imu`; the cloud needs per-point times |
| `/initialpose` (in) | `geometry_msgs/PoseWithCovarianceStamped` | in `map_frame` |
| TF (out) | | `odom -> base` with every scan; `map -> odom` once located |
| `/map` (out) | `nav_msgs/OccupancyGrid` | the stored map (latched); not on a first run |
| `/rko_lio/odometry`, `/rko_lio/frame` (out) | `nav_msgs/Odometry`, `sensor_msgs/PointCloud2` | odometry and deskewed scan |
| `~/status` (out) | `std_msgs/String` | latched: `mapping`, `waiting_for_initial_pose`, `verifying_initial_pose`, `searching`, `localized`, `finished` |
| `~/finish` (service) | `std_srvs/Trigger` | ends the run and adds it to the store |

Ctrl-C also finishes the run and adds it. That takes from seconds to minutes with the size of the
map; the launch file allows 10 minutes before it kills the node. Two hours
of driving (7.2 km in a small simulated world, on a 4-core x86 machine) took 9 minutes, so for longer
sessions or a slower computer call `~/finish` first and wait for its answer. In that run the node needed
up to 720 MiB while driving and 760 MiB while finishing. Memory grows with the length of the session,
by about 275 MiB in the second hour: plan for sessions of up to two hours with 1 GiB.

With `drop_covered: true` (`config/lifelong.yaml`) a place driven again in the same session is kept
once, unless something new stands there. The same two hours then needed 354 MiB while driving, 12 s to
finish and 25 MB in the store instead of 720 MB, with the same pose error. What disappears during the
session stays in the map, as without the option.

`drop_stored: true` does the same across runs: once a run is finished and its place in the stored map is
settled, only what the store does not show yet is added. A run that shows nothing new is not added, and
`~/finish` still succeeds (`store_nothing_new` in its answer). Use both for a robot that works on the same
site every day: `drop_covered` limits the memory of a run, `drop_stored` the size of the store. What has
disappeared since an earlier run stays in the map unless `detect_changes` is on as well.

On outdoor recordings of a real robot (NCLT, eight days of one campus) `drop_stored` saved only 13 % of the space. With
all three options a run needed at most 640 MiB on the eighth day (840 MiB without them), and finishing it took about a minute
on a PC (`docs/roadmap/edge-lifelong-2026-12.md`). `compact_windows` (below) halves the store.

`compact_windows: true` stores the scans a later run is located with (most of the store) rounded to 5 cm: a fifth of
their space, and less CPU time while driving. Older versions of this package cannot read a store with such runs.
`window_sessions: 3` keeps these scans at each place of only the latest three runs, so they stop growing where the robot
always drives; the map keeps every run.

Saving the map after a run uses temporary files in the store, 16 bytes per stored point (570 MB for 17 outdoor runs).
Without room for them it still works, but takes more memory and CPU time.

`detect_changes: true` takes out of the map what is gone: when a run finishes, points of earlier runs
that its scans looked through, from places at least 0.5 m apart, leave the map, and come back when a
later run sees them again. Together with `drop_covered` or `drop_stored` a point also stays when the run
still shows a surface within 0.15 m of it, and so does what lies flat: a pallet, or the lowest
20 to 30 cm of what stood on the floor, can stay in the map. The files of the earlier runs do not change. `~/finish` reports
the numbers (`store_removed_voxels`, `store_restored_voxels`). Something put down and taken away
within one run is not removed by that run, but by a later one, unless `drop_moving` is on.

`drop_moving: true` keeps what moves during a run, such as people, out of the stored map. It needs `detect_changes` with
`drop_covered` or `drop_stored`: when the run finishes, points of its own that its latest scans of each place looked through
are not stored. Twelve people in a simulated building left traces in 7 % of the free floor without it and in 0.2 % with it, and
a run over the same corridors then adds about as much to the store as one without people. It works for the
very first run too, which makes the map: traces in 6 to 9 % of the free floor fell to 0.3 to 0.7 %. Few people are still better then: an exploring
robot covered less of the building among them. A run that never finds its place in the store is not cleaned.

`ignore_walking: true` takes people, and whatever else of their size walks, out of each scan before the odometry sees it. Turn it on
where people walk in long corridors: when several keep the robot's pace there, little tells the odometry that it moves, and it can
slip by metres (simulated: 2.5 to 4 m without it, 0.2 to 0.9 m with it). It takes about a second to tell that something walks. Nav2 still gets these points in the published scans. Something
that stood still so far, is wider than 1.3 m or touches a wall is not taken out. `walking.min_z` and `walking.max_z` are heights
relative to the LiDAR: keep them above the floor and below the ceiling.

Together with it, try `inertial_window: true` in the odometry's parameter file: the odometry then fits its speed to the last 10 s of
IMU data. Without it noise in the speed carries on along a corridor, also while the robot turns on the spot. On its own it does
not stop the slips that people cause. It was tested here in simulation only; on some tunnel recordings of other sensors it made
the odometry worse (`docs/research/geode-hard-evaluation-2026-10.md`).

`/map` is the map as it was when the node started. What has changed since has to come from the scans ("With Nav2").
The height bands of the grid (`grid.*` in `config/lifelong.yaml`) are relative to `base_frame`:
adjust them when that frame is not at the sensor. The same grid as files for `map_server`:

```bash
python3 -m lidarslam.nav_grid $HOME/maps/site --out /tmp/grid
```

## Your own code

`extensions` and `extension_params` load Python classes that can change or drop scans, follow the odometry and the
poses, and propose loops when the session is finished ([guide](https://github.com/rsasaki0109/lidar_slam/blob/develop/docs/extensions.md#in-ros-2)).

## Corrections without a loop

`live_joint_registration: true` in a file of `backend_params_files` corrects `map -> odom` whenever the robot comes back
to a place, also where the loop search finds no loop or is still busy. It takes about a CPU core at each new submap for a
fraction of a second, and memory for the submaps' surfaces. It cannot be combined with `drop_covered`, so not with
`small_computer` either. Results and limits: `docs/research/live-joint-registration-2026-12.md`.

## Small computers

`small_computer:=true` for the launch file turns on the settings of the next two sections together: `config/small_computer.yaml` is loaded after `params_file`, and `malloc_arenas`
is 1. Off by default. It also changes what is stored: `drop_covered`, `drop_stored`, `compact_windows` and `window_sessions: 3` (above). For other values change a copy of
the file and give it as `params_file` without `small_computer`, together with your own settings. Without the launch file, give the node both files, in this order,
and set `MALLOC_ARENA_MAX=1`; `store`, `out_dir`, `odometry_params_file` and `backend_params_files` belong in the first one:

```bash
MALLOC_ARENA_MAX=1 ros2 run lidarslam_lifelong lifelong_node --ros-args \
  --params-file lifelong.yaml --params-file small_computer.yaml
```

Nav2 has two settings of its own, see "CPU time". With all of them the node needed at most 268 MiB in two simulated hours, and node and Nav2 0.6 of one core of a 2.3 GHz Xeon to
keep up. Not measured on a Jetson or a robot.

## Memory

`malloc_arenas:=1` for the launch file (or `MALLOC_ARENA_MAX=1` in the node's environment) makes all threads of the node share one
malloc arena, so that glibc keeps less freed memory. Off by default. Over two simulated hours the node then needed 290 instead of
308 MiB on average in the last quarter hour, and 331 to 339 instead of 346 to 356 MiB at most, for 2 % more CPU time. In a second
drive of two hours with Nav2 connected it was 293 instead of 308 MiB on average, and adding the session at the end needed 11 MiB less. Not measured on
a Jetson or a robot. `drop_covered` (above) matters far more on long runs.

`local_map_compact_points: true` in the odometry's parameter file (or `compact_local_map: true` in `config/lifelong.yaml`) stores the points of its local map in half the space. Off by
default, recommended on small computers: in two simulated drives of 18 minutes the node needed 206 and 220 instead of 221 and 240 MiB
on average and 218 and 233 instead of 238 and 257 MiB at most while driving, for up to about 1 % more CPU time. The poses change slightly and were as
accurate (0.08 and 0.05 m).

`save_memory: true` in `config/lifelong.yaml` gives freed memory back to the system at once. Off by default: use it only where memory is
shorter than CPU time. In two simulated drives of 18 minutes the node needed 202 and 196 instead of 222 and 220 MiB on average, and 21 to 26 MiB
less at its peaks, for 8 to 11 % more CPU time (0.02 s per second), with the same odometry. Over two simulated hours on a stored map it needed 204
instead of 231 MiB, for 7 % more CPU time. Not measured on a Jetson or a robot.

With all of these settings and `drop_covered`, `drop_stored`, `compact_windows` and `window_sessions: 3`, the node that served Nav2 in that drive needed 219 MiB at most
while driving and 268 MiB while adding the session at the end.

The poses of the run are kept in a temporary file in `out_dir`, about 7 MB per hour at 10 scans a second. With one arena and `drop_covered`
the node still grows by 5 to 9 MiB per hour (two simulated hours).

## CPU time

Two settings in `config/lifelong.yaml` lower the node's CPU time on small computers. Both are off by default:

- `odometry_threads: 1`: the odometry spends more on sharing a small scan among cores than it gains. With a Livox Mid-360 one thread
  needs about half the CPU time and gives exactly the same poses. A sensor with many more points may need more threads to
  keep up; the node warns when it drops scans.
- `events_executor: true`: messages come in through rclpy's executor written in C++. rclpy still calls it experimental.

In the simulation (10 scans and 200 IMU messages a second, on a desktop CPU) the node takes about 0.22 instead of 0.31 s of CPU time
per second with both. Not measured on a Jetson or a robot.

How much is enough? With these settings, those under "Memory" and the two of Nav2 below, node and Nav2 together kept up in simulation with 0.6 of one core of a 2.3 GHz Xeon,
but not always with 0.5; with less the robot stops often. Four cores a quarter as fast also kept up. That is one Mid-360 in one building, not a test of a certain computer. If the node
warns about dropped scans, or Nav2's collision monitor stops the robot for a missing transform, the computer is too slow or too busy.

Nav2 then takes as much as this node. Two settings of Nav2 halve that (0.25 to 0.13 s per second in the simulation, with the same goals
reached among people): load its servers into one `component_container_isolated`, and raise the BT navigator's `bt_loop_duration`
from 10 to 100 ms. In one process a crash of any server also stops the collision monitor.
`tools/rne_active_slam_env/ros2/closed_loop.launch.py` shows how (`nav2_composed:=true bt_loop_ms:=100`).

## With Nav2

Use `map` as the global frame of the BT navigator, the behaviour server and the global costmap,
with a static layer on `/map`. Raise the global costmap's `initial_transform_timeout` (60 s by
default): Nav2 aborts its bringup when the robot is not located in that time. On a loaded computer
also raise the BT navigator's `default_server_timeout` (20 ms by default), or goals can be aborted.

`/map` does not show what was put down since the last run. With the static layer alone the planner keeps planning through
it and the robot stands in front of it, so give the global costmap an obstacle layer too. Nav2 cuts obstacles at
fixed heights of the costmap's frame, but the floor of a map is not at one height. Set `level_scan_topic` in
`config/lifelong.yaml` (for example to `/level_scan`): it carries scans in the map frame with heights relative to
`base_frame`, as in `grid.*`.

```yaml
global_costmap:
  global_costmap:
    ros__parameters:
      plugins: ["static_layer", "obstacle_layer", "inflation_layer"]
      obstacle_layer:
        plugin: "nav2_costmap_2d::ObstacleLayer"
        # The layer has its own limit besides the source's. The default, 0, drops all that is lower
        # than the sensor. Set it in the local costmap as well.
        min_obstacle_height: -0.3
        observation_sources: scan
        scan:
          topic: /level_scan
          data_type: "PointCloud2"
          sensor_frame: livox_frame
          min_obstacle_height: -0.3
          max_obstacle_height: 1.0
          obstacle_max_range: 6.0
          raytrace_max_range: 8.0
```

Where people walk, let Nav2's collision monitor limit the speed as well: the controller alone reacts to somebody who
walks towards the robot too late at 1 m/s (`tools/rne_active_slam_env/ros2/nav2_params.yaml` has the settings of the simulation,
and longer timeouts for somebody who stands in the way). Let the slow zone
reach as far beside and behind the robot as there: with `base_shift_correction` somebody who walks along beside the robot is seen farther back than
they are. It is not a safety function: in the simulation somebody who kept walking into the robot's way from the side still touched it twice in 24 goals.

Both scan topics leave out points closer than the odometry's `min_range`. A robot that stands right in front of something
then loses sight of it once Nav2 clears its costmap, and drives into it. `scan_min_range: 0.3` keeps the points from 0.3 m
on, in these two topics only: the odometry and the map do not change. Choose it larger than the distance of the farthest part of the
robot that the sensor sees. These points are not corrected for the robot's motion during the scan (at most
0.1 m at 1 m/s and 10 Hz). What lies outside the sensor's vertical field of view stays invisible near the robot.

Tested in simulation only (`docs/roadmap/edge-lifelong-2026-12.md`, "The lifelong node"), not yet on
a robot.
