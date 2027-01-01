# Edge memory and lifelong SLAM with Nav2 (2026-12)

## Goal

Run the SLAM stack next to Nav2 on a Jetson Orin Nano 8 GB, for as long as the robot works,
mapping a place it keeps revisiting.

**Budget.** The SLAM process (frontend and backend) stays within 1 GiB RSS. More to the point,
it does not grow with run time once the place is mapped. The rest of the 8 GB goes to Nav2,
perception and the OS.

## Why memory grows today

The backend keeps a record per submap (`core/src/graph_based_slam/offline_pipeline.cpp`,
`SubmapRecord`):
- Only the latest `search_submap_num` submaps keep a PCL cloud.
- Every other submap keeps its scan message, packed and compressed in RAM. With
  `submap_cloud_max_error_m`, the coordinates are also quantised.
- The loop-search descriptors and the pose graph grow with the submap count as well.

A robot that keeps revisiting a place therefore grows linearly in memory, even though the map
stops growing. The main candidate fix moves the compressed clouds to disk and reads back only
the ones loop verification needs (the core already reads clouds through a provider, by submap
index). Graph growth on revisits is the second candidate (merging nodes in mapped places).

## Measurement

- `tools/rne_active_slam_env/run_closed_loop.py --route --route-repeat N --rss-log`: drive a
  world's fixed route N times.
- `rss.csv` holds the process RSS and the submap count every 10 s.
- The run log has the backend's submap cloud statistics (stored bytes).

Baseline: tunnel_loop route (398 m) six times, about 2.4 km and 40 simulated minutes, with
the core built from `develop`.

## Baseline (2026-12-21)

Core built from `develop` (3162be5). tunnel_loop route six times, 2,393 m in 2,421 simulated
seconds, 1,541 submaps, 113 loop edges, final-map ATE 3.1 cm.

| time | distance | RSS | submaps |
|---|---|---|---|
| 0 s | 0 m | 108 MiB | 0 |
| 480 s | 472 m | 242 MiB | 305 |
| 960 s | 948 m | 293 MiB | 612 |
| 1,440 s | 1,421 m | 313 MiB | 916 |
| 1,920 s | 1,897 m | 446 MiB | 1,222 |
| 2,400 s | 2,371 m | 506 MiB | 1,527 |

The process grows about 10 MiB per simulated minute, 0.26 MiB per submap. At that rate it would
pass 1 GiB in under two hours. The backend's log puts the compressed submap clouds at
164.1 MiB, which would be 580.9 MiB as PCL clouds. That is 41 % of the 400 MiB growth. The rest,
236 MiB, is still to be found. The harness's per-step timelines (`pose_uncertainty_timeline`,
`active_exploration_timeline`) are the first suspect.

## Where the growth comes from (2026-12-21)

One lap of the route is 254 submaps. The checks behind the table:
- jemalloc heap profiles, first against last dump before `finish`;
- tracemalloc on the Python side;
- `/proc/PID/smaps` per mapping during a run;
- `malloc_trim(0)` at every RSS sample.

| part | size | what to do |
|---|---|---|
| compressed submap clouds | 0.11 MiB per submap | spill to disk (`submap_cloud_spill_path`) |
| freed memory glibc keeps in `[heap]`: loop-search and registration temporaries | 30–40 MiB per lap | `malloc_trim` |
| harness timelines (`pose_uncertainty_timeline`, `active_exploration_timeline`) | about 8 MiB per lap | off outside the evaluation harness |
| the rest: RKO-LIO's local map, descriptors, records | about 10 MiB per lap | bounded or small |

Ruled out:
- jemalloc or `MALLOC_ARENA_MAX=2` changes nothing;
- the Python heap grows by about 3 MiB over 200 s;
- dense-scan retention and RKO-LIO's recovery map are off.

The 26 MiB `downsampleByVoxelCentroid` in the profiles is the refinement in `finish`, which is
temporary.

**Spill equivalence** (one lap): trajectories, loop edges, pose graph and map are byte-identical
with the spill on and off. RSS at the end is 194.6 MiB against 221.1 MiB, with 27.0 MiB spilled.

## Six laps with the fixes (2026-12-21)

| configuration | RSS at 40 min | growth from 8 to 40 min | ATE / loop edges |
|---|---|---|---|
| baseline | 506 MiB | +265 MiB | 3.09 cm / 113 |
| spill + `malloc_trim` at each 10 s sample | **214 MiB** | **+59 MiB** | 3.09 cm / 113 |
| spill + glibc tunables only (`MALLOC_MMAP_THRESHOLD_=131072`, `MALLOC_TRIM_THRESHOLD_=4194304`, `MALLOC_ARENA_MAX=2`) | 317 MiB | +117 MiB | 3.09 cm / 113 |

The spill with `malloc_trim` cuts the RSS by 58 % with identical results. The tunables alone keep
too much. What still grows, about 0.05 MiB per submap (about 90 MiB per hour at 1 m/s), is mostly
the harness's timelines.

Next:
- a backend parameter that trims the heap after each optimization;
- the spill on by default in the live `Session` and the ROS 2 node;
- a six-lap check with the timelines off;
- then merging graph nodes on revisits, for days of running.

## The production-like configuration (2026-12-21)

The configuration:
- `submap_cloud_spill_path` set;
- `heap_trim_interval_submaps: 10`;
- both timelines off;
- `Session(keep_poses=False)`, because `Session.poses` had kept about 1 KB per scan, 22 MiB over
  40 minutes at 10 Hz.

Run: six laps of tunnel_loop.

| time | 0 | 4 min | 8 min | 16 min | 24 min | 32 min | 40 min |
|---|---|---|---|---|---|---|---|
| RSS (MiB) | 108 | 146 | 190 | 176 | 197 | 208 | 208 |

Results:
- From 8 to 40 minutes the RSS moves between 176 and 226 MiB and ends 18 MiB higher. That is
  about 30 MiB per hour, against 506 MiB at 40 minutes for the baseline.
- The trajectory, loop edges, pose graph and map are byte-identical to the baseline.
- The spill file (164 MiB) is gone after the run.

At that rate the 1 GiB budget lasts about a day of continuous driving (816 MiB / 30 MiB per hour
is 27 hours), against under two hours before. This is an extrapolation from one 40-minute run on
x86-64 whose RSS varies by 50 MiB; no Jetson and no longer run was measured. For a robot that never stops,
what is left grows with the submap count: the descriptors, records and pose graph. Merging nodes
on revisits is still the way to make that flat.

## The live ROS 2 node (2026-12-22)

The live node does not use the offline pipeline's store, and needed no port of the spill: it
already had `use_pcd_cache`, which keeps each submap's cloud in a PCD file. The mid360 walking
preset leaves it off.

**Measurement.** The backend input (RKO-LIO's scans and odometry) of three laps of tunnel_loop,
1,195 m in 1,211 simulated seconds, was recorded once. `ros2 bag play` then fed it at 10x to
`graph_based_slam_node` with the walking preset, on x86-64. Every run made 771 submaps and 44
loop edges, and wrote a byte-identical trajectory, loop edges, pose graph and map.

| configuration | RSS after the bag | peak before `/map_save` |
|---|---|---|
| preset | 219 MiB | 285 MiB |
| `malloc_trim` every 2 s (preloaded, not in the node) | 194 MiB | 273 MiB |
| `use_pcd_cache` | 127 MiB | 193 MiB |
| `use_pcd_cache` and `malloc_trim` | 109 MiB | 190 MiB |
| `use_save_map_in_loop: false` | 183 MiB | 193 MiB |
| **`use_pcd_cache` and `use_save_map_in_loop: false`** | **98 MiB** | **102 MiB** |

- **Writing the map in the loop costs the most time.** `use_save_map_in_loop` is on by default and
  rewrites the whole map whenever a loop edge is added or replaced: 163 times in this run. Playing the 121 s and
  working off the backlog, final save included, took 431 s with it and 139 s without. The cost of
  each write grows with the map.
- **The last row is nearly flat.** Between submaps 250 and 750 (two laps over the same tunnel) the
  RSS stays between 90 and 98 MiB. With only the in-loop save off it climbs from 121 to 185 MiB.
- `/map_save` itself still takes memory for a moment: a peak of 186 MiB in the last row.
- The cache takes 113 MB of disk for the 771 submaps.

`ros/lidarslam/param/lidarslam_long_running.yaml` sets the last row. `malloc_trim` was not added to
the node: with the map writes gone there is little left for it.

**A 78-minute drive at real time (2026-12-31).** With the map written in the loop the corrections
came up to 670 s late, without it at most 12.7 s, with the same finished result to the byte.
Since then the map is written only when no submap waits, in at most a tenth of the time: 10.5 s
([measurements](https://github.com/rsasaki0109/lidar_slam/blob/develop/bench_report/data/live_node_2026-12/README.md)).

Not measured here: a Jetson and more than three laps of this tunnel. The other processes (RKO-LIO, the
explorer, Nav2) are in the next section.

## The whole stack with Nav2 (2026-12-22)

RKO-LIO, `graph_based_slam`, the explorer and Nav2 (controller, planner, behaviours, BT navigator,
lifecycle manager) drove the simulated robot until the explorer reported it was done:
`closed_loop.launch.py navigator:=nav2 real_time_factor:=0.5`, with `long_running:=true` for
`lidarslam_long_running.yaml`. One run each on a 4-core x86-64 machine. Memory is sampled every
5 s; the total is the sum of the processes' PSS (shared libraries divided among their users)
without the simulator and `ros2 launch`.

| world, settings | driven | loops | total PSS, max | backend RSS before `/map_save` | ATE |
|---|---|---|---|---|---|
| tunnel_loop s1, long-running | 379 m, 405 s | 0 | 254 MiB | 69 -> 71 MiB | 0.034 m |
| tunnel_loop s1, preset | 375 m, 404 s | 0 | 277 MiB | 69 -> 99 MiB | 0.042 m |
| ladder_tunnels s101, long-running | 833 m, 895 s | 14 | 287 MiB | 69 -> 100 MiB | 0.040 m |

Per process in the ladder_tunnels run:

| process | RSS, max | PSS, max | CPU s per simulated s |
|---|---|---|---|
| graph_based_slam | 105 MiB | 84 MiB | 0.08 |
| RKO-LIO | 73 MiB | 52 MiB | 0.13 |
| Nav2, five processes | 265 MiB | 136 MiB | 0.35 |
| explorer | 39 MiB | 18 MiB | 0.02 |

Reading:

- The whole robot stack stays under 300 MiB, against the 1 GiB set for the SLAM process alone. Nav2
  is the largest part and does not grow, so nothing in it needs trimming for memory.
- The backend jumps from 70 to 99 MiB once, early in the run, then stays at 99-100 MiB
  from 225 to 830 simulated seconds.
- RKO-LIO grows slowly, from 65 to 73 MiB over the same time. Its local map is clipped at 100 m, so
  that part should level off. It also keeps every scan's pose in two vectors
  (`poses_with_timestamps`, `output_poses_with_timestamps`): by their size about 5 MiB per hour at
  10 Hz, without a limit. Which of the two the 8 MiB is was not separated.
- The CPU total is 0.6 s per simulated second here. It says nothing about a Jetson's cores.
- The ATE differences are single, non-deterministic runs: no conclusion about the settings.

Not measured: a Jetson, real time (these runs are at half speed), hours of driving, and the preset
in ladder_tunnels, where its map writes at each loop would show.

## Reusing a map with ROS 2 and Nav2: what exists (2026-12-22)

- **The live ROS 2 node** cannot load an earlier map. Its `relocalization_enable` only returns to
  the same run's map after an odometry failure.
- **`lidarslam.live.Session`** (Python, no ROS 2) has the rest: a long-term store, finding the
  session's place in it (`initial_pose`, `start_near_first_submap`, `relocalize_anywhere`), change
  detection and adding the session. It was evaluated on NCLT (`long-term-mapping-2026-11.md`).
- **Missing:** a ROS 2 node around it that broadcasts `map -> odom` in the store's frame and
  publishes the stored map as an occupancy grid for Nav2.

**Trial in the simulator** (exploratory, one run per row, Mid-360 on the wheeled robot). A first
session along the whole route made the store. The second started elsewhere on the route. Reading,
set before the runs: an anchor within 0.5 m of the truth is right, one farther off is wrong, no
anchor is a miss.

| world | second session | start pose given | result |
|---|---|---|---|
| branches2 | waypoint 6, forward | none | anchored after 24 s, 20 m; 0.01 m off |
| branches2 | waypoint 2, reversed | none | miss (75 m) |
| tunnel_loop | waypoint 2, forward | none | miss (146 m) |
| tunnel_loop | waypoint 2, reversed | none | miss (145 m) |
| branches2 | waypoint 2, reversed | 0.4 m, 5 deg off | anchored after 1.3 s; 0.12 m off |
| tunnel_loop | waypoint 2, forward | 0.4 m, 5 deg off | miss |
| tunnel_loop | waypoint 2, reversed | 0.4 m, 5 deg off | miss |

- **No wrong anchor** in the seven runs. That is too few to claim it does not happen.
- **branches2:** at 10 of the 11 searches of the missed run the right place was the best Scan
  Context candidate, and registration from the true pose succeeded at all 11. The search refuses
  when two verified candidates disagree, which is the likely reason: the world is plain boxes
  that repeat. Not confirmed candidate by candidate.
- **tunnel_loop:** the right place was the best candidate at 2 of 11 searches, and even
  registration from the true pose was refused at 9 of 11. Scans in a bare corridor do not fix the
  position along it.
- **Consequence:** searching anywhere cannot be the only way in. A known start (a dock, or
  RViz's `/initialpose`) comes first; in a bare tunnel that failed too, so the start has to be
  where the geometry is distinct. An initial pose also expires 10 s after the first message, which
  is short for a robot that waits at its dock.
- **Memory:** opening a store of one session added 24-34 MiB. The whole Python session, frontend
  and backend included, peaked at 218-272 MiB in the anywhere runs, without the cloud spill.
- **Stalls:** a scan takes 7 ms at the median, but steps with an inline search took up to 0.45 s. The node needs
  `background_search`.

**Recommendation:** a ROS 2 node that wraps `Session` in place of the RKO-LIO and
`graph_based_slam` nodes, rather than a second node beside them: anchoring, change detection and
the commit all need the session's own submaps and scans, and exist there already. Steps: (1) the
node with `/initialpose`, the start near the first submap, and `map -> odom`; no `map -> odom` until
anchored, so Nav2 waits; (2) the occupancy grid from the store; (3) a second simulated session driven
by Nav2 on the first one's map; (4) then the anywhere search and the commit of the session.

## The lifelong node (2026-12-22)

`ros/lidarslam_lifelong` wraps `Session` as recommended above: `/initialpose` or a start near the
first submap, `map -> odom` only once located, the stored map on `/map` (`lidarslam.nav_grid`), and
the session added to the store at the end if it was located.

**Check in the simulator** (written before the runs). `branches2`, Mid-360 robot, Nav2 driving.
The first run explores from an empty store. A later run starts elsewhere in the world, gets a pose
0.4 m and 5 degrees off on `/initialpose`, and drives to goals given in the first map's frame, planned
by Nav2 on `/map`. Reading: located right if the pose in the map is within 0.5 m of the truth at
every scan after, compared at the pose's own stamp; a run passes if in addition Nav2 reaches every goal without a collision and the
session is added to the store. Controls: a pose 5 m off must be refused, no `map -> odom` may
appear, the robot must not move and the store must stay as it was.

**Results** (real time, one run per row, seed 1; `map` errors against the simulator's truth):

| run | store | start | located | drive | error in the map (rmse / max) | outcome |
|---|---|---|---|---|---|---|
| 1 | empty | - | - | explored 333 m (at twice real time) | saved map 0.027 m | stored |
| 2 | 1 session | pose 0.4 m, 5 deg off | at the first pose, standing | 81 m, 3 of 3 goals | 0.10 / 0.23 m, late TF included | pass, stored |
| 3 | 2 sessions | another place, same offset | at the first pose, standing | 113 m, 3 of 3 goals | 0.09 / 0.17 m | pass, stored |
| dock | 1 session | 1.1 m from run 1's start, no pose | within 2 s, standing | 14 m, 1 of 1 goal | 0.02 / 0.05 m | pass, stored |
| control | 1 session | pose 5 m off | refused every time (30 s) | none, no `map -> odom` | - | store unchanged |

No run had a collision. `branches2` has distinct branches; this says nothing about bare tunnels,
where even a good pose was refused above.

- **Two discarded runs:** the first pair used the wrong origin for run 1's map (seed 1 does not
  start at the world's default start), so the "right" pose was 28 m from any stored submap. It was refused.
- **Memory:** the node grew from about 190 to 259 MiB in 100 s of run 2 and to 277 MiB in 120 s of
  run 3, so its growth over hours is open; with Nav2 the robot's processes took 250-360 MiB (PSS).
  **Adding the session is the peak:** 503 MiB in
  run 2 and 696 MiB in run 3, sampled every 5 s. That peak grows with the store and is what will break the 1 GiB target
  first (its cause and the fix are in the next section). The grid takes a separate
  process of 330-400 MiB for a few seconds at the start.
- **A hang at shutdown, not explained:** one early control run finished its session but the process
  never ended after Ctrl-C. It did not recur in 18 attempts. The node then used rclpy's own signal
  handling with a multi-threaded executor; it now handles the signal itself and runs one executor
  thread, and all 15 stress shutdowns and the three later runs ended. The cause was not identified.

**Not done:** a Jetson or a real robot, changes in the environment (`detect_changes`), the anywhere
search through this node, and a store with many sessions. Next: the memory of adding a session.

## The memory of adding a session (2026-12-22)

**Cause.** Not the export, as first assumed: it already streams the map. The height correction before
the commit (`lidarslam.height_check`) loaded every stored point, three times, and so did the
occupancy grid. Peak RSS of each step alone, starting at about 100 MiB:

| step | 3 sessions, before | 3 sessions, now | 15 sessions, now |
|---|---|---|---|
| export | 215 MiB | 209 MiB | 361 MiB |
| height correction (tilt, profile, check) | 569 MiB | 260 MiB | 387 MiB |
| occupancy grid | 691 MiB | 212 MiB | 356 MiB |

The three sessions hold 4.0 million points; the 15 are these five times over. Points are now read in
pieces (`_core.store_point_chunks`, `Store.visit_points`), and only the ground, or counts per cell,
is held. On the real three-session store the corrections, the written submap poses and the grid were
identical to the old code's.

**Growth while driving.** With a store the process grew 6 MiB/min faster than without one. The cause was
OpenBLAS (numpy), which keeps a work area per core and touches ever more of it. With one thread
(`OPENBLAS_NUM_THREADS=1`, set by the node) a run of 240 s ended at 130 instead of 180 MiB, and the
extra growth was gone. Python programs that use `Session` directly have to set it themselves.

**Run 3 again**, same start, goals and two-session store, alone on the machine:

| | before | now |
|---|---|---|
| node, last 20 s of driving | 270-277 MiB | 236-250 MiB |
| node, peak while adding the session | 696 MiB | 352 MiB |
| grid process | 397 MiB | 200 MiB |
| error in the map (rmse / max) | 0.09 / 0.17 m | 0.09 / 0.14 m |
| goals | 3 of 3 | 3 of 3 |

One more repeat, made while other heavy measurements ran, peaked at 304 MiB but reached only 2 of 3
goals: Nav2's behaviour tree waited 20 ms (`default_server_timeout`) for its planner and gave up. The
robot was located throughout. A slower computer may need a longer timeout.

**Still open:** growth over hours next to Nav2 was not measured; the export and the correction still
grow with the store, by about 10 MiB per session of this size.

## Two hours with Nav2 on a stored map (2026-12-22)

**Rule** (written before the run). `branches2`, the store with run 1, an initial pose 0.4 m and 5 degrees
off, then Nav2 drives laps of the same five goals for 7200 simulated seconds, at twice real time;
at the end the session is added to the store. `default_server_timeout` is 200 ms. It passes if

- the node's RSS stays below 1 GiB, adding the session included,
- the pose in the map is within 0.5 m of the truth at every scan after locating, at its own stamp,
- every goal is reached, without a collision, and the session is added.

Reported besides: the node's growth over the second hour, and what that means for 8 hours.

The first attempt did not drive: Nav2 started 3 s after the simulator process, before its first
`/clock`, and aborted its bringup. The launch file now starts it 1 s after the simulator's first
frame instead of after a fixed delay. That attempt was stopped and the run started again.

**Result: fail**, on memory. 7,154 m driven.

| rule | result | |
|---|---|---|
| node below 1 GiB, adding the session included | about 0.75 GiB at the end of the drive, **2.6 GiB** while finishing | **fail** |
| pose within 0.5 m at its own stamp | 0.24 m at most, 0.11 m rmse, no worse in the second hour | pass |
| goals, collisions | 245 of 245, none | pass |
| session added | yes, 10 minutes after the drive ended | pass |

The pose error uses the final `store_from_session`; the height corrections do not enter (it is
horizontal).

**While driving** the node's mean RSS was 273 MiB at 10 minutes, 424 at one hour and 725 at two: 180 MiB
per hour in the first hour, 310 in the second. At that last rate it passes 1 GiB after about three hours
and needs at least 2.5 GiB for eight. The robot's whole stack (PSS) reached 932 MiB. That is ten times the 30 MiB per hour of the six-lap run
above. Its cause is not known. The keyframe windows are not it: they are already on disk. Kept poses
(about 1 KB per scan, 36 MiB per hour at 10 Hz) explain a small part.

**While finishing**, RSS rose by 1.1 GiB within 5 s of the start of the final optimization. By the
code and the sizes, that is the copy of all submap clouds for the offline refinement (`refine`, on by
default): 56.0 million points of 24 bytes are 1.25 GiB. The refinement writes `trajectory_refined.tum`; the
stored session takes its poses before it, so the node does not need it. The rest is not split up yet; one
part is the 508 MB of stored clouds, which are read back into memory together before they are written.

**Late poses.** The pose in TF was up to 2.6 s old at twice real time (99 % within 0.9 s in the worst ten
minutes), 2.6 m on the ground; the pose itself was right. Which work held it up was not looked at. It
matters on a slower computer.

**The store** grew from 32 to 745 MB by driving the same 0.15 km loop 49 times: every lap is kept in
full. The next session has to read all of it.

Next: turn `refine` off in the node and write the stored clouds one at a time; find what grows while
driving; do not store places again that the map already covers.

## The two-hour run again, with the finish and the driving memory reduced (2026-12-22)

**Rule** (written before the run): the one of the first run, with the same command.

**Changes.**
- The node sets `refine: false`.
- A stored session's scans stay on disk until each is used (`map_store::storedCloud`): writing a session,
  the export, the height correction and the grid read one submap's scan at a time.
- The height correction compares the new session's ground submap by submap instead of holding it.
- The grid looks up the path's height once per cell, at its centre, not once per point.
- `Session.poses` keeps numbers (200 bytes per pose), not dicts (over 1 KB).

On the 745 MB store of the first run, each step alone, starting at 99 MiB:

| step | before | now |
|---|---|---|
| export | 1094 MiB, 35 s | 294 MiB, 35 s |
| height check | 816 MiB, 86 s | 202 MiB, 25 s |
| occupancy grid | not finished in 280 s | 188 MiB, 8 s |

The exported map and the check's result are identical, and so are the trajectories and the stored submaps of
a small test log. Of the grid's 72,918 known cells of the three-session store, 61 changed, all between free and
unknown.

**What grows while driving.** The run's speed commands were replayed through `Session` without ROS, with
jemalloc's heap profile. From 1500 to 2700 s the live heap grew by 64 MB. About 45 MB of it is the running
pose-graph optimization: after each accepted loop closure it solves the graph of all submaps from the start,
and on a loop driven again and again the matrix fills in faster than the distance grows. It is freed after
each solve, but one is running most of the time. The loop search itself kept up (16 submaps behind at 2640 s).

**Result: pass.** 7,231 m driven in 7,319 simulated seconds.

| rule | first run | this run | |
|---|---|---|---|
| node below 1 GiB, driving | 827 MiB at most | 719 MiB at most | pass |
| node below 1 GiB, adding the session | 2,627 MiB at most | **759 MiB** at most | pass |
| pose within 0.5 m at its own stamp | 0.22 m at most, 0.11 m rmse | 0.22 m at most, 0.09 m rmse | pass |
| goals, collisions | 245 of 245, none | 250 of 250, none | pass |
| session added | yes, after 612 s | yes, after 539 s | pass |

(The first run's table above says 0.24 m; both columns here come from one script.) Node and Nav2 together
reached 866 MiB (PSS).

**Growth remains.** The mean RSS was 358 MiB halfway and 632 MiB in the last ten minutes: about 275 MiB in
the second hour, against 310 before. At that rate the node passes 1 GiB between three and four hours, and
eight hours need at least 2.3 GiB; the growth speeds up, so rather more. One session of two hours fits,
a working day does not.

**Also open.**
- Finishing takes 9 minutes here, and the launch file kills the node 10 minutes after Ctrl-C. A longer session
  on a slower computer would be cut off before it is stored. `~/finish` has no such limit, but its
  caller has to wait as long.
- The pose in TF was still up to 1.4 m behind at twice real time (99 % within 0.5 s in the worst ten minutes).
- The store again grew to about 750 MB: every lap is kept in full.

All of these get worse with the number of times a place is driven, so the next step is not to keep places
again that the map already covers.

## Keeping a place once (`drop_covered_submaps`) (2026-12-22)

**Idea.** A submap leaves the pose graph and the map when it is 30 submaps old and the submaps kept from
earlier in the same session (at least one loop distance of travel before) show all it shows. Its scan is
dropped. Memory, the graph, the finishing time and the store then grow with what is new.

- *Covered* (`submap_coverage.hpp`): of its 0.3 m cells within 15 m, at least 97 % hold a point of the
  8 nearest kept submaps within 6 m, in the cell or beside it, and no connected group of 8 or more cells is
  uncovered. On the store of the two-hour run (110 of the submaps of laps 2 to 8 against lap 1) the lowest share
  was 98.3 %, the median 99.7 %. The connected group is for objects that were not there before.
- A registration near the submap must tie its lap to an earlier one, so a drifted lap is never compared.
- The submap after a gap keeps its place by one edge taken from the optimized graph (a *carried* edge). The
  odometry across the gap is weakened by the submaps it spans.
- The loop search takes the optimized poses, not the odometry's: the odometry was up to 76 m off after
  two hours, and the lap before, which kept the candidates in range so far, is gone.
- The trajectories still hold every pose: a dropped submap keeps its place next to the kept one.
- Off by default. Not with GNSS, change detection, store tracking or the uncertainty timeline.

What it gives up: a place is kept as it was first seen in the session. An object that goes away leaves nothing
new to show, so it stays, as it does without the option. Submaps of *earlier sessions* do not count: every session
still adds its own first lap.

**Rule** (written before the runs). The two-hour run with the same command and `drop_covered: true`,
compared with the run above. It passes if

- everything the rule of the first run asks for still holds,
- the node's mean RSS in the last ten minutes is at most 30 MiB above that at half time (above: 275 MiB),
- the pose error at its own stamp is at most 0.02 m worse (rmse, above: 0.09 m),
- of the 0.3 m cells of the map stored above, at least 98 % hold a point of the new map, in the cell or beside it,
- the next session finds its place in the new store,
- in a replay of 20 minutes in which a 0.8 m box appears after 12, the box is in the stored map.

**Result: pass.** 7,228 m driven in 7,308 simulated seconds, 49 laps.

| | run above | `drop_covered: true` | |
|---|---|---|---|
| node's RSS while driving | 719 MiB at most | 354 MiB at most | pass |
| mean RSS, half time -> last ten minutes | 358 -> 632 MiB | 295 -> 317 MiB | pass (+21) |
| adding the session | 539 s, 759 MiB at most | **12 s**, see below | pass |
| pose error at its own stamp | 0.22 m at most, 0.09 m rmse | 0.22 m at most, 0.10 m rmse | pass |
| goals, collisions | 250 of 250, none | 250 of 250, none | pass |
| submaps, size of the session | 4646, 720 MB | 159, 25 MB | |
| pose in TF behind | up to 1.4 m | up to 0.46 m | |
| node's CPU time per simulated second | 0.75 s | 0.36 s | |

- *Finishing memory.* The sampler looks every 5 s, so it saw the 12 s of finishing about three times and may have
  missed the peak. In the 20-minute replays, where the kernel's own peak was read, finishing took up to 404 MiB
  with about as many submaps.
- *Map.* 99.8 % of the cells of the stored map (both sessions) hold a point of the new one. For the
  session alone it is 97.8 %: one lap has 2 M points where 49 have 57 M, and thin or far surfaces fill in with
  repetition. 100 % of the new map's cells are in the old one.
- *Next session.* It found its place in the new store and drove its five goals, at most 0.20 m off
  (rmse 0.12 m). It added 14 MB of its own.
- *Box.* In the 20-minute replay the box, 1.2 m beside the path from minute 12 on, is in 11 kept submaps, all from
  the lap that first saw it; 154 of 754 submaps were kept, 16 more than with the box out of the way. (A first replay had it
  8 m away by a mistake in the script; it was kept there too, in two submaps.)
- *Unchanged without the option.* A 300 s replay with 7 loop edges, searched in line, gave byte-identical submaps, loop
  edges, optimized trajectory and map before and after the change.

At 21 MiB per hour, eight hours would need about 450 MiB. That is an extrapolation; what still grows
was not looked at, beyond the kept poses (7 MiB per hour).

**Open.** One simulated world without people. A crowd is new in every lap, so there more submaps would be kept. Earlier
sessions do not count as cover, so the store still grows by a lap per session. Jetson and a real
robot are not measured. The option stays off by default.

## Correction to `drop_covered_submaps` (2026-12-23)

The check read each submap's points after the memory that held them had been freed: a cloud restored from its
compressed or spilled form was destroyed before the loop over its points began. The option could therefore have
crashed or judged on wrong points; off, the code is not reached. Fixed by holding the cloud. The runs of the
section above were made with the faulty code. A 15-minute replay with loop searches in line, before and after the fix,
gave byte-identical submaps, loop edges and trajectory (137 of the submaps kept), so the freed memory was still
intact there. The two-hour run itself was not repeated.

## Keeping a place once across sessions (`drop_stored`) (2026-12-23)

**Idea.** `drop_covered_submaps` compares a drive only with itself, so every session still adds its own first
lap (14 MB a day in the simulated world). With `Session(drop_stored=True)` (node: `drop_stored`), a finished session
that was located, corrected and passed the height check is compared with the sessions committed before it. Only its
submaps that show something new are added; a session without any is not added, and the finish still
succeeds.

- The same comparison and the same limits as within a session, against the points the map holds: a point that change
  evidence or an edit removed covers nothing.
- After the corrections, because only then is the session's place in the store final. A session that lies badly on
  the stored map is not covered by it, so it is kept.
- Later sessions never cover earlier ones and only the latest can be rolled back, so nothing loses its cover.
- The trajectories keep every pose. Memory while driving does not change: the session is mapped as before.
- Off by default. Not with change detection, store tracking or `assess_update`: they need every submap.

Development check on the store of the two-hour run (faulty code above, one session of 159 submaps after the first of
204): 31 submaps show something new; the check took 0.5 s.

**Rule** (written before the runs). Six more "days" of 300 s (about two laps each) on the store with the first
session, replaying the speed commands of three recorded Nav2 drives in turn with other sensor noise every day,
through the session as the node runs it, once with `drop_covered` alone and once with `drop_stored` as well. On days
5 and 6 (of 2 to 7) a 0.8 m box stands 1.2 m beside the path. It passes if, with `drop_stored`,

- every day is located, and its pose error is at most 0.02 m worse (rmse) than without,
- days 3, 4, 6 and 7 together add at most 15 % of what they add without,
- the box is in the stored map after day 5,
- at the end, of the 0.3 m cells of the map stored without the option, at least 98 % hold a point of the map stored
  with it, in the cell or beside it,
- a run with Nav2 through the node on the resulting store is located, reaches its goals without a collision
  and finishes successfully.

**Result: fail on one point,** the pose error of day 6; everything else passes.

| rule | `drop_covered` alone | with `drop_stored` | |
|---|---|---|---|
| located | 6 of 6 days | 6 of 6 days | pass |
| pose error (rmse), days 2 to 7 | 0.102, 0.114, 0.107, 0.111, **0.108**, 0.142 m | 0.102, 0.114, 0.108, 0.111, **0.151**, 0.117 m | **fail** (day 6: +0.043) |
| added on days 3, 4, 6 and 7 | 79.8 MB | 4.9 MB (6 %) | pass |
| box in the map after day 5 | yes | yes, in 14 submaps | pass |
| cells of the map without the option | | 99.3 % | pass |
| Nav2 run on the resulting store | | located, no collision, 5 of 5 goals, 0.12 m rmse, 1 of 93 submaps added | pass |

The sessions of the store grew from 32 MB to 152 MB without and to 44 MB with the option. Finishing took 14 s instead of
18 to 21 s from day 3 on, with the same peak (at most 418 MiB).

*Day 6.* It repeats: of eight starts with other noise on the store after day 5, two were about 0.045 m worse with the
option (0.159 and 0.165 against 0.111 and 0.122 m), the other six within 0.003 m. A start is
registered against single stored submaps, and those two used one that the option had made the nearest. That submap is the
best placed one there (0.02 m off), and the two starts were the more accurate ones (within 0.016 m, the others 0.03 m). All
runs then share a heading error of about 0.19 degrees; with the others the offset at the start happens to cancel
part of it. So nothing says that the option makes locating worse, but which submap a start uses changes the
error by some centimetres, and the limit of 0.02 m per day did not allow for that.

**Open.** One simulated world without people; Jetson and a real robot are not measured. Objects that vanish stay in the map.
The first session on a store is always kept in full. The option stays off by default.

## Taking out what is gone (`detect_changes` with the two options) (2026-12-23)

**Idea.** `detect_changes` exists since November: points of earlier sessions that a session's scans look through (at least
8 times and 8 times as often as they are hit, from places 0.5 m apart) leave the map. It was refused together with
`drop_covered` and `drop_stored`, so a robot that keeps its store small also kept every box that was carried away. What
stood in the way:

- *The scans.* They wait for the height corrections at the end, one per submap, in memory. With either option they
  wait on disk instead, and of each 2 m square and heading only the latest four are kept: the disk they need grows with
  the site, not with the time driven, and the latest state counts.
- *Submaps that were left out.* A scan taken there moves with the nearest submap that stayed.
- *The record.* It listed every stored voxel a scan had touched. Now only the decisions that change the map are stored.
- *A session with nothing new* that sees something gone is added with one submap, to carry the record.
- What the session itself takes out no longer covers its submaps.

Without either option nothing changes. `filter_new_points` stays refused with both.

Development check, one more drive without the box on the store after day 5 above: of 1968 points in the box's volume, 109
stay (all on the floor), the record takes 35 kB, and 0.5 % of the other points leave too, half of them within 2 cm of a
point that stays. Finishing took 25 s instead of 14 s: tracing takes about 0.15 s per scan.

**Rule** (written before the runs). The six days above again, same noise and speed commands, with `drop_covered`, `drop_stored` and
`detect_changes`, against the same days without `detect_changes`; then day 8 without the box and day 9 with it in the
same place again. "Box points" lie in its volume, more than 0.1 m above the floor. It passes if

- every day is located, and its pose error (rmse) is at most 0.05 m worse (0.02 m proved to be less than what the choice
  of the start submap does),
- after day 6 the map holds at least 80 % of the box points it holds without the option, after day 7 at most 5 % of those
  of day 6, and after day 9 the box is back, with at least half of those of day 6,
- at most 1 % of the 0.3 m cells of the map without the option (box excluded, days 2 to 7) have no point left in the cell or
  beside it after day 7, and at most 1 % after day 9,
- the sessions of days 2 to 7 take at most 1.5 times the space, and finishing needs at most 50 MiB more,
- in the grid for Nav2 the box's place is occupied after day 6, free after day 7 and occupied after day 9,
- a Nav2 run through the node on the store after day 8, with the option, is located, reaches its goals without a
  collision and finishes successfully.

**First result: fail.** Located on every day, pose error at most 0.007 m worse, 0.6 % of the cells lost, and the Nav2 run passed
(5 of 5 goals, no collision). But:

| rule | result | |
|---|---|---|
| box points after day 6: at least 80 % | 92 % | pass |
| after day 7: at most 5 % of day 6 | 6.4 % | **fail** |
| after day 9: at least half of day 6 | 34 % | **fail** |
| grid at the box after day 7: free | 9 cells of 121 occupied | **fail** |
| space of days 2 to 7: at most 1.5 times | 1.6 times | **fail** |
| finishing: at most 50 MiB more | about 107 MiB more | **fail** |

Every day some ten thousand voxels that had nothing to do with the box left the map or came back. Days lie a few
centimetres apart, so rays pass just beside a stored wall or floor that is still there; and a box that came back 10 cm
off was not recognized as the one that had been removed.

**Change.** With `drop_covered` or `drop_stored`, the decision also asks what the finished session itself shows:

- a voxel leaves the map only if the session shows no surface within 0.15 m of it; with that safeguard, four rays that
  pass it, four times as many as hit it, are enough instead of eight,
- a removed voxel comes back when the session shows a surface within 0.15 m and its scans do not look through it.

The backend is released before the scans are traced, and only the changes are built instead of all votes. On the recorded scans of days 2,
7 and 9 of the first round (used to choose this, so no proof): 1631 instead of 16630 voxels removed on day 2, 1.5 % of the box
points left on day 7, 86 % back on day 9. `detect_changes` alone decides as before.

**Second round** (rule written before the runs): the same criteria, with other sensor noise on every day in both arms and the box
in another corridor. The Nav2 run is repeated as well.

**Second result: closer, still a fail.** Located on every day, at most 0.010 m worse, finishing with the same peak, the grid right on
all three days, Nav2 with 5 of 5 goals and no collision; 1.7 % of the box points left on day 7, 88 % back on day 9. But 76 % instead
of 80 % of the box points on day 6 (none had been removed: fewer submaps carried the box), 1.3 % instead of 1 % of the cells
lost, and 1.504 instead of 1.5 times the space.

The lost cells are floor: 577 points in 365 cells, one per cell in the median, none higher than the floor. Rays pass just
above a sparsely seen floor. The criteria had missed what this does to Nav2's grid: 98 m² of it turned from free to unknown by the removals of
six days. The holes also let later sessions add the place again, which costs the space.

**Change.** A connected group of voxels that is less than 0.3 m high does not leave the map. In the records of the second round
this drops 1616 of the 1627 removals of day 2 and none of the 470 at the box on day 7. The price: something flat, such as a
pallet or a cable duct below 0.3 m, stays in the map after it is gone.

**Third round** (rule written before the runs): again other noise in both arms and another place for the box; the criteria as before, with
two differences:

- the box on days 6 and 9 is compared by the 0.15 m voxels of the box in the map without the option that hold a point of the other map
  in the voxel or beside it (at least 80 % and 50 %), because the number of points depends on how many submaps carry it,
- in addition, the removals turn at most 1 % of the free cells of the grid into unknown ones after days 7 and 9.

**Third result: still not all.** Space 1.03 times that without the option, 0.2 % of the cells lost, the box complete on
day 6 and 98 % of its voxels back on day 9, no pose error worse than without on days 2 to 7, finishing with the same peak, Nav2 with 5 of 5 goals and no collision. But:

- 19 % instead of 5 % of the box points were left on day 7, all within the lowest 0.3 m above the floor, below what the
  grid takes for an obstacle: near the floor the session shows a surface within 0.15 m.
- 2.2 % instead of 1 % of the free cells of the grid became unknown, 17 of 121 at the box: floor connected to something higher.

**Change.** Of a group, only columns at least 0.3 m high leave the map, and what lies 0.3 m above the group's lowest voxel. On
the records of the third round no free cell becomes unknown any more (3 cells in total), all 121 cells at the box are free on day 7, and no
0.3 m cell is lost. The lowest part of a box still stays.

**Fourth and last round** (rule written before the runs): other noise, another place for the box, the criteria of the third
round. The 5 % of day 7 will be missed again if the box's lowest part stays; it is reported as it is.

**Fourth result: fail on one point,** the floor that becomes unknown; everything else passes. No further round.

| rule | result | |
|---|---|---|
| located, pose error at most 0.05 m worse | 8 of 8 days; the same on days 2 to 7 | pass |
| box after day 6: at least 80 % of its voxels | 100 % | pass |
| after day 7: at most 5 % of the points of day 6 | 0 of 1224 | pass |
| after day 9: at least 50 % of its voxels | 100 % | pass |
| lost 0.3 m cells after days 7 and 9: at most 1 % | 0.12 %, 0.11 % | pass |
| space of days 2 to 7: at most 1.5 times | 1.03 times (12.7 against 12.4 MB) | pass |
| finishing: at most 50 MiB more | same peak (at most 417 against 426 MiB) | pass |
| grid at the box: occupied, free, occupied | yes; free in all 121 cells after day 7 | pass |
| free cells made unknown after days 7 and 9: at most 1 % | 1.9 %, 1.9 % | **fail** |
| Nav2 on the store after day 8 | located, 5 of 5 goals, no collision, 0.12 m rmse | pass |

The unknown floor is 12.5 m² in 18 patches, 8 m² of it around one corner where something taller left the map and took sparse floor
points with it. The whole driven path is still free and in one piece. A drive that shows the floor there again brings it back.

Finishing takes 16 to 23 s instead of 11 to 17 s. The kept scans take 27 MB on disk while driving (300 s, two laps).

**Limits.** One simulated world without people. What is flat or lower than about 0.3 m may stay in the map after it is gone (19 % of the box
points in the third round, none in the fourth). What appears and disappears within one session leaves with a later one. The thresholds
were chosen on the rounds above. Off by default.

## The three options on a real robot's recordings (rule written 2026-12-23, before the comparison)

Everything above is one simulated world without people. NCLT has the same campus driven by a Segway on many days of 2012 (Velodyne
HDL-32E, people, parked cars, seasons; ODbL 1.0), and earlier checks used it (long-term-mapping-2026-11.md).

- **Data:** the eight windows of `bench_report/data/long_term_2026-11/nclt/windows.json` in date order: 2012-01-15, 02-18, 05-11,
  05-26, 06-15, 11-04, 11-16, 11-17 (6 to 10 minutes each, every 6th return), odometry from `rko_lio_nclt.yaml`, nothing tuned.
- **Arms:** P, plain (clouds spilled to disk as in the node), and L, the same with `drop_covered`, `drop_stored` and
  `detect_changes`. Each day is located in the arm's own store from day 1 on and committed when it was. Played as fast as it goes, in line.
- **Seen before this rule:** days 1 and 2. Day 1 dropped nothing in L. On day 2 in P, only 18 of the 143 submaps within 1 m of day 1's
  path count as covered, so the space criterion is likely to fail. The thresholds stay as they are for this run.

L passes when:

1. every day that P locates is located by L too,
2. no day's process goes over 1 GiB (peak resident memory, driving and finishing),
3. after day 8 the store takes at most 0.6 times the space of P,
4. at most 1 % of the 0.3 m cells that at least four sessions of P show are missing in L's map (no point in the cell or beside it),
5. of the cells that one session of P alone shows, within 10 m of the paths of at least four sessions and 0.3 m or more above
   the ground of the nearest submap, L's map holds at most half (what came and went),
6. the horizontal error to the ground truth after the start was found, with the store frame fitted once on day 1, is at most 0.10 m
   larger than P's on each day,
7. each day takes less time than it lasted, and finishing at most 60 s.

**Result: fail, 3 of 7 criteria pass** (`bench_report/data/edge_lifelong_2026-12/nclt/{P,L}.jsonl`). The options do no harm to the map
or the poses, but on these recordings they do not keep the store small, and finishing takes too much memory.

| criterion | result | |
|---|---|---|
| 1. located on every day P is | 7 of 7 days after the first, both | pass |
| 2. at most 1 GiB | L: 943 MiB on day 4, 1217 on day 5, 2662 on day 8; P: 836 on day 8 | **fail** |
| 3. at most 0.6 times the space of P | 0.87 times (1486 against 1706 MB, exported map included) | **fail** |
| 4. at most 1 % of the cells of four or more sessions missing | 0.81 % | pass |
| 5. at most half of the cells of one session alone | 92 % still there | **fail** |
| 6. horizontal error at most 0.10 m above P's | at most 0.01 m above P's (rmse 0.45 to 1.38 m, P 0.50 to 1.38 m) | pass |
| 7. finishing at most 60 s | L 70 to 162 s from day 2 on, P 74 to 83 s from day 5 on | **fail** |

Criterion 6 was first scored with the poses in each session's own frame (errors of 137 to 250 m in both arms); the table has the
poses in the store frame (`trajectory_store.tum`). The two chains ran at the same time, beside the conversion of the later days, so
the times are too long by an unknown amount. Day 8 again, alone but under a profiler: 139 s for L and 99 s for P. Driving itself was
4 to 5 times faster than the recording.

**Where it comes from** (day 8 again, step by step):

- *Memory:* tracing loads the evidence of every stored voxel (309 to 1554 MiB). The removal masks, Python sets of tuples, are built
  three times (+550 MiB beside the evidence, and to 1330 MiB from 328 on their own when the map is exported). Both grow with the
  store and the number of removed voxels.
- *Space:* the keyframe windows for finding the start again are 1076 of L's 1486 MB, the submaps 161 MB, the exported map 155 MB,
  the evidence 24 MB.
- *Covered submaps:* on days 4, 5 and 8, 95 to 100 % of the submaps lie within 1.5 m of earlier paths, but L keeps 73 %, 68 % and
  100 % of them. On day 2, submaps within 1 m of day 1's path have 5.8 % uncovered cells and a largest group of 12 (medians;
  limits 3 % and 8).
- *Time:* of day 8's finishing, exporting the map took 18 to 25 s in both arms and the steps of the options about 55 s in L.
- Not looked into: why most of what one day alone shows stays although 26 % of L's stored points are marked as removed.

The thresholds came from the simulation and are not retuned on this data here: these eight days are now seen.

**Fixed: the memory of finishing** (criterion 2). With `drop_covered` or `drop_stored`, the stored voxels and the rays of the kept
scans now wait in a file in the run's output directory (removed afterwards), and one tile of the site with at most a million voxels
is traced after the other; only what leaves the map is held for the whole site. The removal masks are sorted arrays of 12 bytes per
voxel instead of Python sets. The same eight days again (`L_tiled.jsonl`), highest resident memory in MiB:

| day | 1 | 2 | 3 | 4 | 5 | 6 | 7 | 8 |
|---|---|---|---|---|---|---|---|---|
| P | 246 | 562 | 546 | 588 | 672 | 719 | 788 | 836 |
| L before | 250 | 453 | 593 | 943 | 1217 | 1579 | 2119 | 2662 |
| L now | 246 | 458 | 507 | 530 | 555 | 582 | 632 | 637 |

- *Same decisions:* on days 3, 4 and 7, every kept scan was given to both methods in one run: 0.18, 0.35 and 1.34 million rows,
  all identical. Between two runs of a day about 0.01 to 0.5 % of the decisions differ, also with the code from before, because the poses
  depend on when the background optimization finishes.
- *Time:* finishing takes 129 s on day 8 and up to 154 s (run alone; before, beside the other chain, 141 and up to 162 s): criterion 7
  still fails. About 26 s of day 8 are the change evidence, the rest is mostly the height correction and the export of the map,
  which the plain arm has too.
- Criteria 3 and 5 (space, things of one day) are unchanged. `detect_changes` without the drop options still holds all evidence in memory.

## Less CPU time as well (rule written 2026-12-23, before the confirmation runs)

Measured on the seen days first. Day 5 (2012-06-15, 520 s) on the store of days 1 to 4 took 156 s of CPU time to drive and 137 s to
finish. The largest parts of finishing were the search of the tilt (52 s, a Python loop over the submaps for each of 1089 tilts), the
rays of the change evidence (38 s, a hash table lookup per crossed cell), reading the stored ground three times, and compressing the
keyframe windows again to renumber them (15 s under the profiler). While driving, compressing each window took 24 ms.

Changed, with the same results (the height correction, the coverage and the committed submaps to the bit; the decisions of the change
evidence identical on the same scans):

- the heights are compared for all submaps at once, and the stored ground is read once for the three steps that use it,
- the evidence finds its voxels with one bit per cell in blocks of 8 x 8 x 8 cells; on the scans of day 5 this takes 14 s of CPU time
  instead of 52, and 4 instead of 35 with `detect_changes` alone, with 22 to 32 MiB less memory,
- windows are renumbered by copying them compressed.

New option, off by default: `compact_windows` stores the keyframe windows rounded to 1.25 mm as differences between neighbours: 4.0
instead of 10.9 bytes per point, 4 instead of 24 ms to compress. Located in the store of days 1 to 4 with its windows converted (575 to
214 MB), day 5 was found at the same time, 1.4 mm and 0.01 degrees from before.

**Confirmation on days this work has not used:** the windows of `fresh_windows.json` in date order: 2012-01-08, 02-04, 02-12, 02-19,
2013-04-05, converted and run as the eight days before. Both arms use `drop_covered`, `drop_stored` and `detect_changes`: L with the
code of develop (cd98793), E with this branch and `compact_windows`. One run at a time, in line, on the same PC. E passes when:

1. every day that L locates is located by E too,
2. the CPU time of finishing, summed over days 2 to 5, is at most 0.6 times L's, and finishing takes at most 60 s on every day,
3. the CPU time of driving, summed over the days, is not above L's,
4. no day's highest resident memory is more than 5 % above L's, driving or finishing,
5. the store takes at most 0.6 times the space of L's,
6. the horizontal error to the ground truth is at most 0.02 m larger than L's on each day,
7. at most 1 % of the 0.3 m cells of L's map are missing in E's (no point in the cell or beside it).

**Result: fail, 6 of 7 criteria pass** (`bench_report/data/edge_lifelong_2026-12/nclt/fresh_{L,E}.jsonl`):

| criterion | result | |
|---|---|---|
| 1. located on every day L is | 4 of 4 days after the first, at the same times | pass |
| 2. finishing | CPU time 0.44 times L's (115 against 262 s); at most 34 s (L 67 s) | pass |
| 3. driving | CPU time 0.93 times L's (556 against 597 s) | pass |
| 4. memory at most 5 % above L's | 522 against 476 MiB on day 2 (+10 %); the other days -3 to +1 % | **fail** |
| 5. at most 0.6 times the space of L's | 0.46 times the sessions, 0.53 times with the exported map (449 against 839 MB) | pass |
| 6. horizontal error at most 0.02 m above L's | at most 0.01 m above | pass |
| 7. at most 1 % of L's cells missing | 0.002 % | pass |

On 2012-02-12 both arms are 3.33 m off (rmse; the other days 0.42 to 0.88 m). This change does not touch it, and it was not looked into.

The eight seen days with E's settings (`E.jsonl`): finishing takes 48 s on day 5 (L_tiled 134 s) and 62 s on day 8 (129 s, up to 154 s on
day 7), so the 60 s are still missed by 2 s there; the sessions take 613 instead of 1324 MB; the highest memory is 638 MiB (637).

**Fixed after this: the memory of the ground comparison** (criterion 4). The highest point of day 2 was the comparison of the ground,
in both arms: it looked up 64 neighbours of 50000 points at once, 200 MiB beside what the backend still holds. With 5000 at a time the
three height steps need 90 instead of 246 MiB more on day 2 and 240 instead of 300 on day 5, in the same time and with the same result.

The same five days again with this fix (`fresh_E_fixed.jsonl`; they are seen now, so this shows the fix and does not turn the result
into a pass). Highest resident memory of finishing in MiB, with the CPU time of finishing in seconds:

| day | 1 | 2 | 3 | 4 | 5 |
|---|---|---|---|---|---|
| L | 311, 2 s | 476, 65 s | 483, 65 s | 500, 67 s | 636, 66 s |
| E | 303, 2 s | 522, 25 s | 471, 26 s | 504, 30 s | 623, 34 s |
| E fixed | 314, 2 s | 383, 18 s | 417, 23 s | 507, 27 s | 629, 34 s |

The other numbers are those of E. Days 4 and 5 do not go down, so another step has the peak there; it was not looked into. CPU times
differ by 10 to 25 % between runs of the same code (driving day 2: 173 and 130 s). Nothing was measured on a Jetson.

## Which stored scans to keep (rule written 2026-12-23, before the confirmation runs)

With `compact_windows` the keyframe windows are still about 60 % of the store (376 of 613 MB on the eight seen days), and searching the
whole store for the start takes 4 to 7 s of CPU time per try. Tried on the seen days: every 14th keyframe of days 3 to 8 within 2 m
of the stored path (136) is searched in the store of the days before it, with the windows cut in different ways. Found means within 4 m of where the
session was committed (day 7 itself is up to 5 m off the ground truth); nothing was found at another place in any arm.

| windows of the earlier days | found | windows before day 8 |
|---|---|---|
| all | 118 | 376 MB |
| at each place of the latest 3 / 2 / 1 sessions that have one within 1.5 m | 118 / 116 / 91 | 300 / 235 / 153 MB |
| at each place of the first 3 / 2 sessions | 116 / 114 | 312 / 241 MB |
| thinned to 0.3 / 0.4 / 0.5 m instead of 0.2 m | 113 / 111 / 91 | 245 / 193 / 145 MB |
| rounded to 5 / 10 cm instead of 1.25 mm | 118 / 117 | 196 / 162 MB |
| rounded to 5 cm, latest 2 | 115 | 122 MB |

Rounding coordinates costs nothing here and thinning the points does. Plain rounding would move a floor or wall as a whole by up to half
a step, so each point is shifted by its own known part of a step before rounding and back after; a floor then keeps its height within
1 mm, in the same space. `compact_windows` now rounds to 5 cm this way (it was not released yet; windows of the first version can still
be read). New option, off by default: `window_sessions` keeps at each place only the windows of the latest so many sessions, once a
session is committed. The submaps, and so the map, are not touched. Meant for use: 3.

**Confirmation:** 13 days in date order, the eight seen days and the five of `fresh_windows.json` (2012-01-08, 02-04, 02-12, 02-19,
2013-04-05), which the choice above has not used; the measurements of CPU time before have. All options as for E. A: the code of develop
(ce5d756) with `compact_windows`. B: this branch with `compact_windows` and `window_sessions: 3`. One run at a time, in line. B passes when:

1. of every 7th keyframe of the four fresh days after the first, searched in A's store of the days before with all its windows and
   with those B keeps (latest 3, 5 cm), B finds at most 3 percentage points fewer,
2. it finds none more than 4 m off that A does not,
3. every day A locates while driving is located by B too, on no fresh day more than 10 s later,
4. the horizontal error to the ground truth is at most 0.02 m larger than A's on each day,
5. the stored sessions take at most 0.5 times the space of A's after the 13 days,
6. the CPU time of driving and finishing, summed over the days, is at most 1.05 times A's,
7. no day's highest resident memory is more than 5 % above A's.

**Result: not passed (4 of 7).** (`windows_A.jsonl`, `windows_B.jsonl`)

| | A | B | |
|---|---|---|---|
| 1. found, of 139 | 106 (76.3 %) | 108 (77.7 %) | passed |
| 2. more than 4 m off | 0 | 1 (9.8 m) | **failed** |
| 3. located while driving | 12 of 12 | 12 of 12, never later | passed |
| 4. horizontal error | | at most 0.01 m larger | passed |
| 5. stored sessions | 985 MB | 549 MB (0.557) | **failed** (0.5) |
| 6. CPU time | 2608 s | 2540 s (0.97) | passed |
| 7. highest resident memory | 791 MiB | 848 MiB; +11 % on 2012-11-04, +9 % on 2013-04-05 | **failed** |

*Memory.* This was a mistake here: a submap without a window was not left out of the search, as assumed when `window_sessions` was
written. The matcher takes the submap's own cloud instead and holds it in memory, about 140 MB on the last day. Such submaps are now
marked and really left out; describing and searching the store of the last day then peaks at 194 MB instead of 347 (A: 252).
Reading a window also needs 2.9 instead of 4.7 MB of temporary memory, with the same points.

*Off by more than 4 m.* Every second keyframe of that day (117) gives one such place for A (10.8 m) and none for B, so both have them.
A session starts only after two keyframes agree, and none started at a wrong place.

*Size.* The windows shrank to 0.33 times (653 to 214 MB); the rest is mostly the map's own clouds (264 MB), which both keep.

The clouds that stood in also took part in the choice of 3 above, so it was measured again without them: every 14th keyframe of
the 12 days after the first (261), all in A's store.

| windows of the earlier days | found | more than 4 m off | windows before the last day |
|---|---|---|---|
| all | 203 | 0 | 614 MB |
| rounded to 5 cm, latest 3 | 207 | 1 | 205 MB |
| rounded to 5 cm, latest 2 | 205 | 2 | 158 MB |

It stays at 3.

**Second confirmation (rule written 2026-12-23, before the runs):** four days not used in this work: the 2nd, 5th, 8th and
11th of the twelve unused days that pass the area (`new_windows.json`: 2012-02-02, 03-25, 08-20, 12-01), run in this order as days 14 to
17 on the stores of A and B above. In B's store the submaps without a window are marked first, as the corrected code would have done. A as
before, B with the corrections. B passes when, on these four days:

1. of every 7th keyframe searched as in 1 above, B finds at most 3 percentage points fewer,
2. the share B places more than 4 m off is at most 1 percentage point above A's (looser than before, as both have such places),
3. every day A locates while driving is located by B too, at most 10 s later,
4. the horizontal error to the ground truth is at most 0.02 m larger on each day, so no session starts at a wrong place,
5. the stored sessions grow by at most 0.6 times what A's do,
6. the CPU time of driving and finishing, summed, is at most 1.05 times A's,
7. no day's highest resident memory is more than 5 % above A's.

**Result: 6 of 7, so not passed as a whole.** (lines 14 to 17 of `windows_A.jsonl`, `windows_B.jsonl`)

| | A | B | |
|---|---|---|---|
| 1. found, of 195 | 133 (68.2 %) | 135 (69.2 %) | passed |
| 2. more than 4 m off | 0 | 1 (4.5 m; 0.5 %) | passed |
| 3. located while driving | 4 of 4 | 4 of 4, at the same time | passed |
| 4. horizontal error | 0.55 to 0.79 m | at most 0.01 m larger | passed |
| 5. growth of the stored sessions | 347 MB | 156 MB (0.45) | passed |
| 6. CPU time | 1185 s | 1166 s (0.98) | passed |
| 7. highest resident memory, per day | 792, 865, 910, 998 MiB | 855, 876, 987, 967 MiB (+8, +1, +8, -3 %) | **failed** |

By day B finds 28, 43, 30 and 34 against 34, 34, 32 and 33: on the first day clearly fewer, on the second more. (The searches of A
for the last three days were run again one at a time: the machine had run out of memory with four at once.)

*Memory, looked at afterwards.* The peak is in the export of the map after the session is stored, which does not read the windows. Run once
more from the same store (A's, day 2012-08-20) the two peak at 991 and 987 MiB, and before the export at 764 and 744; while driving B
stays below A on all four days. Repeated runs of one day with the same code differed by 5 % too (771 to 811). So no
cause in these options was found, but the criterion as written is not met.

*For the 1 GiB aim* this matters more than the difference: with 17 days in the store the export alone comes to nearly 1000 MiB with
either code, and it grows with the map.

## A smaller export (2026-12-24)

What took the memory and the time, on the store of 17 days (36 million stored points, 11 million after the 0.1 m downsampling):

- `map.pcd` was written from the whole map in memory, and the compressing writer holds further copies of about its size. The
  downsampled map now goes to a temporary file, the grid cells are written in groups of 2 million points, and `map.pcd` is compressed
  in pieces of 8 MB.
- The downsampling works in passes of 2 million points, and every pass read all submaps again: 15 times. Now they are read twice, the
  second time to sort their points into a temporary file by pass.
- The change evidence of a session was read whole, as 64-bit integers, and copied. It is read 200 000 rows at a time.

| | before | now |
|---|---|---|
| export alone: peak | 834 MiB | 264 MiB |
| export alone: CPU time | 55 s | 15 s |
| reading the change evidence: peak | 526 MiB | 253 MiB |
| 2012-08-20 on the 17-day store: peak while exporting | 987 MiB | 376 MiB |
| the same: CPU time to finish | 152 s | 117 s |

All 183 files have the same points; 182 are the same byte for byte, `map.pcd` differs by the seams between the pieces (476 bytes more).
The temporary files need room next to the export: 570 MB here while downsampling and 170 MB until the map is written, one
partly after the other. Without room the passes read the submaps again, as before. No Jetson was measured.

The highest point of that session was then committing it to the store: 766 MiB.

## Committing a session in less memory (2026-12-24)

The steps between the end of a drive and the export, on the store of 17 days with the same day (2012-08-20) as an update:

- The back end's keyframes and scans (130 MiB) were held until the height corrections were done, though the session was already
  written. They are now released first.
- The height corrections kept the stored ground (2.7 million points) in 64-bit arrays with a search tree. It is now one array of 12 bytes a point,
  sorted into cells.
- Of the voxels that rays passed (3.6 million here), most had left the map in earlier sessions. They were all held with their
  counts, only to know how high the group around a voxel reaches. Now only those still in the map are held, and of the rest the
  height range in each cell of 0.3 m.
- The points of the new session wait in the evidence file and not in memory, the removal masks are not copied, and they are
  not read again for the coverage.
- The stored voxels are sorted by cell numbers that are computed once, and a ray is followed only as long as it can reach the part of the site
  in memory.

| | before | now |
|---|---|---|
| highest while committing | 768 MiB | 394 MiB |
| height corrections: CPU time | 26 s | 12 s |
| tracing and deciding what left the map: CPU time | 47 s | 31 s |
| what the store covers already: CPU time | 8 s | 5 s |
| all of finishing, with the export: CPU time | 111 s | 78 s |

The corrections, the 951 435 decisions and the coverage of every submap are the same values as before, computed from the same state by both
versions. Change evidence written this way holds 32-bit instead of 64-bit integers; earlier versions read it too. The highest point of the whole
session, driving included, is now these 394 MiB, on a PC; no Jetson was measured. One run each.

## The whole stack with Nav2 again, all options on (rule written 2026-12-24, before the runs)

The two-hour run of "Keeping a place once" with the same command, world and store (its first session only), now with the code of
develop (740c534) and `drop_covered`, `drop_stored`, `detect_changes`, `compact_windows` and `window_sessions: 3`. The earlier run
had `drop_covered` only. Then three short runs of the same five goals in real time, each on the store the one before left, and one
on a store of 15 sessions. "Together" is the node and Nav2's five processes, as PSS, without the simulator and the script that sends
the goals. Every second is sampled, and the kernel's own peak of the node is read as well. It passes if

1. node and Nav2 together stay below 1 GiB in every run, finishing included,
2. the node's mean RSS in the last ten minutes of the two hours is at most 30 MiB above that at half time (earlier: +21),
3. the pose in the map is within 0.5 m of the truth at its own stamp and at most 0.02 m worse than 0.10 m (rmse) in the two hours,
4. every goal is reached without a collision, in every run,
5. the node's CPU time per simulated second while driving is at most 1.05 times the earlier 0.36 s,
6. every short run finds its place.

One run each on the PC of the runs above. The simulator shares it, so the CPU times are those of the processes, not a load.

**Result: pass**, with two things to know, below. 7,230 m in 7,344 simulated seconds at twice real time, then the short runs.

| | two hours | short 1 | short 2 | short 3 | 15 sessions |
|---|---|---|---|---|---|
| node + Nav2, PSS at most | 459 MiB | 370 | 402 | 352 | 402 |
| of it Nav2 alone, at most | 143 MiB | 142 | 142 | 141 | 147 |
| node's own peak (kernel, RSS) | 359 MiB | 265 | 294 | 273 | 296 |
| node's CPU per simulated second, driving | 0.345 s | 0.323 | 0.323 | 0.327 | 0.326 |
| finishing: time, CPU | 10 s, 9.7 s | 5 s, 5.0 s | 6 s, 5.7 s | 5 s, 5.0 s | 30 s, 30 s |
| goals, collisions | 250 of 250, none | 5 of 5, none | 5 of 5, none | 5 of 5, none | 5 of 5, none |
| pose in TF behind | up to 1.13 m | up to 0.28 m | up to 0.27 m | up to 0.29 m | up to 0.38 m |

1. Pass. The node's own peak and Nav2's, added as if at the same moment, are 502 MiB.
2. Pass: 287 MiB around half time, 310 MiB in the last ten minutes (+23). It still grows.
3. Pass: 0.21 m at most, 0.097 m rmse.
4. Pass. 5. Pass: 0.345 s, by the same script 0.354 s in the earlier run. 6. Pass.

Against the earlier two hours with `drop_covered` alone, the other four options change little here: 459 MiB against 461, since that run
adds one session to a store of one. They are for stores of many sessions.

- *The pose in TF stood still nine times.* For 0.5 to 1.1 simulated seconds (0.25 to 0.55 s of wall time) in the two hours, so it was
  up to 1.13 m behind a robot at 1 m/s, against 0.46 m in the earlier run. The pose at its own stamp stayed right. The rule does not
  cover this. The node's CPU time in those seconds is not unusual, and the cause is not known: the node or the shared PC. In the
  four runs in real time it was at most 0.38 m behind.
- *The run on 15 sessions took a detour.* On the way to the last goal the planner found no path west for about 25 s and went round the
  east side (223 m instead of 143). `/map` had specks of obstacles in the free corridor: 126 of 10,800 cells. That store is 3 sessions
  copied five times, and the 3 alone give 3 cells. A cell is an obstacle from 2 points on, so copies turn a single stray point into one.
  The run did not clean them (167 cells after it). The store of the two hours and the short runs has 6 to 13 such cells and no trend over 5
  sessions. So the memory and time of this run count, its route does not; 15 different sessions have not been driven.
- Not measured on a Jetson or a robot.

## Why the pose stood still (2026-12-24)

Another run like the two hours above (twice real time, all five options, the simulator and Nav2 on the same PC), with the wall time,
CPU time, wait for a CPU and page faults of every message written down. A scan that stopped the node for 412 ms had used 10 ms of CPU
time and waited 0.1 ms for a CPU; 403 ms were in the change detection's `observe`. That writes the scan of each new submap to disk
and deletes an older one, on the thread that processes the scans: the pose waited for the disk. The scans that later
sessions are located against were written on that thread too. `detect_changes` was off in the earlier two hours.

**Change.** Both are written by a thread of their own, at most 32 writes waiting (then the scans wait, so memory stays bounded).

**Rule (written before the runs with the change).**

- *Slow disk on purpose:* 300 simulated seconds, old and new code, where every 20th of these writes takes 0.5 s longer. It passes if the
  old code shows the stops (the test works) and the new code has no message over 250 ms and the pose in TF at most 0.5 m behind.
- *As it is:* 5,000 simulated seconds with the new code. It passes if no message waits over 250 ms, the pose in TF is at most
  0.5 m behind, the node's own peak is at most 20 MiB and its CPU time per simulated second at most 5 % above the timed run with the
  old code, every goal is reached and nothing is hit.

**Result, slow disk on purpose.** The old code stopped 22 times for 0.56 to 0.57 s, the pose 1.0 to 1.3 m behind. The new code did not
stop: the 0.5 s went by on the writer's thread. The bridge still saw the pose 0.55 m behind once, so by the letter of the rule (0.5 m) it
fails.

**Most of the lag is the measurement's.** In the whole timed run with the old code (5,150 simulated seconds) the bridge saw the pose more than 0.5 m behind
39 times, up to 3.8 m, but the disk stopped the node once. Around the other moments the node finished its scans every 45 ms as usual. So in
a run of 1,000 simulated seconds with the new code another process, which does nothing else, wrote down every `/tf` message. When the bridge
saw the pose up to 1.07 m behind, the newest pose had reached that process long before: over the whole run it was never more than 0.3 s old.
The simulator's bridge does its simulation step and its TF messages on one Python thread, one call at a time, and at twice real time it
falls behind with the messages. This also holds for the "pose in TF behind" of the runs above: those numbers are upper bounds.

**Rule for the long run, changed before it:** the pose's age is measured by that process, at most 0.5 simulated seconds, instead of by the
bridge. The rest stays.

**Result, as it is: fail.** 5,012 simulated seconds, no collision, the same memory (peak of the node 340 MiB, before 345) and CPU time (0.404 s per
simulated second, before 0.403), pose at its own stamp 0.26 m at most. But two messages stopped the node for 534 and 341 ms, in the backend's
C++ (`add_odometry`), and the pose was up to 1.2 s old. 167 of 170 goals were reached. During the first stop neither `map -> odom` nor
`odom -> base` came, Nav2 could not transform its goal and gave up two goals. (The third was the planner's: NavFn found no path in the
0.5 m grid in five tries, with no stop near it.)

**Second change.** The backend writes on the scan thread as well: the submap clouds that leave RAM, the holes for the dropped ones, and
the causal trajectory. A writer thread of its own does these now, at most 16 MiB waiting. A cloud is read from RAM until it is on
disk, and stays there when it cannot be written (tried with a 64 KiB disk: same outputs).

**Rule for the runs with both changes** (the short pair had been run when this was committed, the long run not). A shim around the node's
file calls writes down each one over 50 ms with its thread, and can make every 10th write of a submap cloud take 0.5 s longer.

- *Slow on purpose,* 200 simulated seconds, before and after the second change: before, messages over 250 ms; after, none.
- *As it is,* 5,000 simulated seconds: the rule above, and no file call over 50 ms on the scan thread. A goal the planner gives up
  with no message over 250 ms in the 10 s before is counted, but is not the node's.

**Result, slow on purpose: pass.** Before: the 9 slow writes were on the scan thread, messages took up to 538 ms, the pose was up to 1.1 s old,
and 2 of 5 goals were reached. After: the 11 slow writes were on the writer's thread, no message took over 105 ms, the pose was at most
0.2 s old, and all 5 goals were reached.

**Result, as it is: pass.** 5,130 simulated seconds, 5,063 m.

| | old code | first change | both changes |
|---|---|---|---|
| longest message | 412 ms | 534 ms | 128 ms |
| pose's age at most (separate process) | not measured | 1.2 s | 0.2 s |
| goals, collisions | 175 of 175, none | 167 of 170, none | 175 of 175, none |
| node's own peak (kernel, RSS) | 345 MiB | 340 MiB | 349 MiB |
| node + Nav2, PSS at most | 444 MiB | 445 MiB | 451 MiB |
| node's CPU time per simulated second, finishing included | 0.403 s | 0.404 s | 0.397 s |
| pose error at its own stamp | 0.20 m at most | 0.26 m | 0.20 m |

No watched file call took over 50 ms on any thread, so the disk did not happen to wait in this run: it shows that the changes cost nothing, and
the pair with the slow disk shows that they work. The longest messages left are the scans kept for later sessions (`windows.advance`),
about 70 ms at each new submap. The bridge saw the pose up to 3.5 m behind in the same run, where it was never more than 0.2 s old. One
run each, in simulation on a PC.

## Fifteen different sessions with Nav2 (2026-12-24)

The store of 15 sessions above was three sessions copied five times. Here 14 more drives, each different, are added one after the other
to the store of one first run (419 s, 204 submaps). Nav2 drives each of them in simulation (`branches2`, twice real time) on the map
that the drives before left, with all five memory options as in the runs above. One random seed (20261224) picks for each drive:

- the start (six places are used) and a rough pose for it, up to 0.3 m and 5 degrees off,
- eight goals of 22 places in a random order, and the sensors' noise,
- two crates of 0.6 to 0.8 m beside a wall of the loop (new launch argument `crates`): one stays for three drives, one for a single
  drive. None is where a crate stood before.

**Rule** (written before the runs). One run of each drive, none repeated or left out. It passes if

1. every drive is located, reaches its eight goals without a collision, and is added to the store (or has nothing new),
2. the pose at its own stamp is never more than 0.5 m off, and the mean rmse of the last three drives is at most 0.05 m above that of the
   first three,
3. the node's own peak until the driving ends is, at most in the last three drives, not more than 50 MiB above the most in the first three, and
   node and Nav2 together stay below 1 GiB,
4. the node's CPU time per simulated second while driving is, on average in the last three drives, at most 1.1 times that of the first three,
5. in the grid after the last drive, at most 0.1 % of the known cells that are free in the world and more than 0.5 m from walls, pilasters and
   any place of a crate are occupied (the copied store had 1.2 % in one corridor),
6. of the crates that are gone, and whose place a later drive passed within 5 m, at least 90 % have left the grid: at most 10 % of the
   cells of their footprint are occupied,
7. the last seven drives add at most as much to the size of the stored sessions as the seven before.

The peak while finishing, the time it takes, the unknown part of the grid and the size after each drive are reported as well.

**First round, as it is: fail on point 1.** The store took all 14 drives, and points 2 to 7 pass. But on three drives (4, 7 and 13) the
robot stood against a crate for 100 to 150 s, and two of 112 goals were given up.

| rule | result | |
|---|---|---|
| 1. located, eight goals, no collision, stored | 110 of 112 goals; drives 4, 7, 13 touch a crate | **fail** |
| 2. pose error at most 0.5 m; rmse, last three against first three | 0.24 m; 0.115 against 0.084 m | pass |
| 3. node's peak, last three against first three; with Nav2 | 329 against 306 MiB; 417 MiB | pass |
| 4. CPU time per simulated second, last three against first three | 1.05 times | pass |
| 5. occupied cells in free space: at most 0.1 % | 0.037 % (21 of 56,395) | pass |
| 6. crates gone and passed again: 90 % out of the grid | 16 of 17 | pass |
| 7. growth, drives 8 to 14 against 1 to 7 | 12 against 20 MB (32 MB at first, 64 MB at the end) | pass |

*Why.* Each time it was a crate that was not there before. Three things came together, none in the map:

- The planner of the simulator setup saw only `/map`, the map as it was at the start. It planned past the crate's corner again and again.
- Nav2's obstacle layer has a height limit of its own besides the one of its source, and its default of 0 was in effect: everything lower
  than the sensor (0.5 m) was dropped, in the local costmap as well. With the planner's obstacle layer alone added, a crate of 0.7 m
  stayed invisible although several hundred points of each scan lay on it.
- The scan leaves out what is closer than 0.7 m (the odometry's `min_range`). Once the robot stood at the crate and Nav2 had cleared its costmap,
  nothing was there any more.

*Change.* The planner has an obstacle layer, and both layers have the limit of -0.3 m. The floor of the stored map lies 0.5 m lower at
one end than at the other, more than the band allows, so the node can publish a scan in the map frame with heights relative to
the robot (`level_scan_topic`, twice a second, off by default). With crates in the middle of the corridor the old setup
missed both goals; the new one reached all three without touching anything, one of them where the floor of the map is lowest.
What the scan leaves out near the robot has not changed.

**Second round** (rule written before the runs): 14 new drives from another random seed (20261225: starts, goals, noise and crates), again from
the store of the first run, with the new setup and the same seven points.

**Second round, as it is: point 6 fails by its letter, the others pass.** All 112 goals were reached and nothing was touched.

| rule | result | |
|---|---|---|
| 1. located, eight goals, no collision, stored | 112 of 112 goals, no collision, all stored | pass |
| 2. pose error at most 0.5 m; rmse, last three against first three | 0.24 m; 0.090 against 0.104 m | pass |
| 3. node's peak, last three against first three; with Nav2 | 324 against 316 MiB; 421 MiB | pass |
| 4. CPU time per simulated second, last three against first three | 1.09 times | pass |
| 5. occupied cells in free space: at most 0.1 % | 0.032 % (17 of 53,916) | pass |
| 6. crates gone and passed again: 90 % out of the grid | 15 of 17 (88 %) | **fail** |
| 7. growth, drives 8 to 14 against 1 to 7 | 11 against 19 MB (32 MB at first, 62 MB at the end) | pass |

- *The two crates of point 6* are not there any more. 14 and 19 % of the cells of their footprints are occupied by the wall: the crates stood
  0.1 m from it, and the points left lie 0.10 to 0.15 m in front of its true place, reach above the crate, and are as dense as beside it.
  The rule should have left out the strip along the wall. Looked at after the result, so it stays a fail.
- *Point 4* was first computed with the 9 to 15 s of CPU time that finishing takes, which the rule leaves out: 1.11 times then. The first
  round has 1.05 times either way. Single drives differ more than that (0.34 to 0.45 s per simulated second).
- *The levelled scan costs something.* While driving the node took 0.36 s per simulated second in the median drive, 0.33 s in the first round. The
  drives differ, so this is only a rough figure.
- *Peaks* of point 3 are over the whole run, finishing included, which is stricter than the rule. While driving they are 317 and 315 MiB at
  most in the two rounds, over all runs 342 and 334 MiB.
- The part of the free floor that the grid does not know shrank from 49 to 37 %.

No third round. One run of each drive, in simulation on a PC.

## Obstacles right in front of the robot (2026-12-24)

The scans for Nav2 leave out points closer than the odometry's `min_range` (0.7 m). The new option `scan_min_range` (off by default) adds them
again from the given distance on, taken from the raw scan, in the two published scans only. The odometry and the map do not get them.
Taking them out of a scan of 20,000 points needs 0.14 ms.

**Rule** (written before the runs). On copies of the store of the second round, with `scan_min_range` 0 and 0.3 in turn:

1. five starts with a crate of 0.7 m, 0.7 or 0.9 m high, 0.5 m in front of the robot, whose goal lies behind it: with 0.3 all five goals are
   reached and nothing is touched. What happens with 0 is reported.
2. drives 2, 8 and 12 of the second round once more each way: with 0.3 all goals are reached without a collision, the node's CPU time while
   driving is on average at most 5 % more, its peak at most 15 MiB more, and the pose's rmse at most 0.02 m worse.

**Result, as it is: pass.**

| crate 0.5 m in front of the robot at the start | `scan_min_range` 0 | 0.3 |
|---|---|---|
| three starts, crate 0.7 m high | stood against it until the time was up, goal not reached, all three | reached in 13 to 15 s, nothing touched |
| two starts, crate 0.9 m high | reached, nothing touched | reached, nothing touched |

| three whole drives, mean | 0 | 0.3 |
|---|---|---|
| goals, collisions | 24 of 24, none | 24 of 24, none |
| node's CPU time per simulated second while driving | 0.390 s | 0.392 s |
| node's own peak | 298 MiB | 308 MiB |
| pose error (rmse) | 0.102 m | 0.107 m |

- The 10 MiB come from one drive (304 against 334 MiB), in the moment its end is processed; the other two have the same peak both ways.
  In the second round above, without the option, the same drives peaked at 306, 315 and 324 MiB, so single runs differ this much anyway.
- Something lower than the sensor's field of view close to the robot is still not seen.

One run each, in simulation on a PC. On a real robot the distance has to clear the robot's own body, which the simulated one does not have.

## People walking about (2026-12-24)

So far nothing moved in the simulated runs. Now 12 people (boxes of 0.45 x 0.45 x 1.7 m) walk between random places of the 4 m corridors and rooms at
0.8 to 1.3 m/s (`tools/rne_active_slam_env/people.py`, launch argument `people`). A person stops while the robot is within 1.2 m in front
of them and goes elsewhere after 6 s. They do not look sideways or behind, so there the robot has to keep clear. The simulator counts a
contact but does not stop the robot at a person.

**Rule** (written before the runs). Five different drives of eight goals from a new random seed (20261226), added one after the other to the
store of the first run, once with 12 people and once with none, everything else equal and with the setup above
(`scan_min_range` 0.3). It passes if, with people,

1. all 40 goals are reached, without a collision with the world and without a contact with a person,
2. the pose is never more than 0.5 m off, and its rmse at most 0.05 m above that without people (mean of the five),
3. after each drive at most 0.1 % of the known free cells more than 0.5 m from walls are occupied in the grid (people walk there, so
   every trace of them counts),
4. the node's own peak is at most 50 MiB and its CPU time while driving at most 15 % above those without people (mean of the five),
5. the stored sessions grow by at most 1.5 times as much as without people.

**Result, first round: fail.** The runs were stopped after three of the ten drives, because the verdict could not change any more.
With people, and in brackets the first drive without:

| | drive 1 | drive 2 |
| --- | --- | --- |
| goals reached | 8 of 8 (8 of 8) | 5 of 8 |
| contacts with people | 5 | 5 |
| free cells occupied | 6.8 % (0.005 %) | 7.2 % |
| new submaps | 175 of 186 (20 of 159) | 126 of 168 |
| growth of the sessions | 21 MB (3 MB) | 36 MB in two drives |
| pose rmse / max | 0.089 / 0.18 m (0.078 / 0.15 m) | 0.125 / 0.20 m |

People do not disturb the pose, but everything after it. Part of drive 2 ran while a compiler was working on the same PC.

- *Traces.* A run took out of the map what earlier runs had left, and nothing of its own. So a passing person made a submap "new", and the store kept
  both. New option `drop_moving` (off by default; with `detect_changes` and `drop_covered` or `drop_stored`): before the run is compared with
  the store, its own latest scans of each place are traced through its own submaps. Points that they looked through at least four times,
  and four times as often as they hit them, are not stored, nor those within 0.45 m of them that were hit at most
  twice (few scans can look through a part of somebody). On two recorded drives this took 99.5 and 99.7 % of the people's points and 0.04 and
  0.02 % of the points of walls above the floor.
- *Contacts.* The controller kept 1 m/s until a second before a contact. From the scan to the wheels takes about
  0.35 s, and somebody who walks towards the robot comes closer meanwhile. Nav2's collision monitor now has the last word on the
  speed (`ros2/nav2_params.yaml`): half speed with something in a zone up to 2.4 m ahead, and never less than 2 s to what lies on the present curve.
- *Goals.* The controller gave up after 0.5 s with somebody in the way, and then again because the costmap that it had just
  cleared was not updated within 0.3 s. It now waits 5 s before it plans again, and the costmaps get 1 and 3 s.

**Second round** (written before the runs). The same five points, with `drop_moving` and the new Nav2 settings in both arms, five other
drives (seed 20261227, none used for tuning), and at real time: at twice the speed, as in the first round, every delay counts double for
somebody who walks towards the robot. The two arms run side by side on the PC.

**Result, second round: fail on points 1 and 3, pass on the others.** Five drives in a row with 12 people and without:

| | 12 people | nobody | |
| --- | --- | --- | --- |
| 1. goals reached | 40 of 40 | 40 of 40 | |
| 1. collisions with the world | 0 | 0 | |
| 1. contacts with people | 2 | - | fail |
| 2. pose rmse (mean), max | 0.117 m, 0.31 m | 0.094 m, 0.28 m | pass |
| 3. free cells occupied after each drive | 0.16, 0.23, 0.19, 0.17, 0.25 % | 0.09, 0.08, 0.09, 0.11, 0.10 % | fail (0.1 %) |
| 4. peak of the node (mean) | 335 MiB | 288 MiB | pass (+47) |
| 4. CPU per simulated second | 0.371 s | 0.366 s | pass (+1 %) |
| 5. growth of the sessions | 11 MB | 9 MB | pass (1.2 times) |

- *Contacts.* Both happened side by side: in drive 3 a person who walked next to the robot came closer at an angle, in drive 4 the robot itself
  moved over to somebody next to it. The zone of the collision monitor looks ahead only. In the first round the robot drove into people ahead of it five
  times per drive; that did not happen any more. A drive with people takes 19 % longer.
- *Traces.* 0.2 % is 69 to 130 cells of 0.1 m in the whole building, against 7 % before, and they do not pile up over the drives. They are parts of
  people that only few scans could look through. The limit was too close to what a run without people leaves (0.08 to 0.11 %).
- *Memory and time.* The peak comes when the run is finished. While driving, people make more submaps look new, which stay in memory until the end. The largest
  peak was 346 MiB. Finishing took 12 to 17 s with people and 10 to 15 s without.

**Limits.** Simulated people are boxes that walk on straight lines, stop for the robot in front of them and never look aside; there are no legs, groups or people who stand
still for the whole run (those are stored, and leave the map when a later run looks through them). The first run, which makes the map, is stored as
it is. A Jetson and a real robot are not measured.

### Somebody who walks beside the robot (2026-12-24)

Both contacts of the second round happened beside the robot. To see them often enough, the simulator can now let somebody appear 1.3 m to the side of the
driving robot again and again and walk along at 0.85 to 1.15 m/s, on a line that crosses the robot's after 4 to 8 m (`person_beside:=true`).
With the settings of the second round the robot touched them five and nine times in one drive of eight goals, met about 25 times.

**Causes.** The slow zone of the collision monitor is narrow beside the robot. Widening it was not enough: `base_shift_correction` moves the points of a scan
back by the way the robot has driven since. That is right for what stands still, but somebody who walks along at 1 m/s is then
seen about 0.35 m farther back than they are, and outside a zone that ends 0.2 m behind the sensor.

**Change** (`nav2_params.yaml` of the simulation): the slow zone is 0.8 m wide to both sides all along, from 2.4 m ahead to 0.7 m behind.
In the drive used to find it: 0 contacts (settings before: 9), 452 s instead of 397 s.

**Rule, written before the runs.** New goals (seed 20261228), each drive starting from the same stored map, in real time, the settings
before and after side by side: three drives with the person beside the robot, five with 12 people walking about, two with nobody.

1. Person beside: no contact with the new settings, and at least three with the old ones in total (otherwise the test shows nothing).
2. 12 people: no contact with the new settings, and not more than with the old ones.
3. All goals reached and no collision with the world in every drive with the new settings.
4. Drives with nobody take at most 10 % longer than with the old settings.

**Result: fail on point 1, pass on points 2 to 4.**

| | settings before | new settings | |
| --- | --- | --- | --- |
| 1. contacts, person beside, 3 drives (goals 24 of 24 in both) | 21 (5, 8, 8) | 2 (1, 1, 0) | fail |
| 2. contacts, 12 people, 5 drives (goals 40 of 40 in both) | 1 | 0 | pass |
| 3. collisions with the world | 0 | 0 | pass |
| 4. time, nobody, 2 drives | 738 s | 745 s | pass (+1 %) |

- Both remaining contacts happened in a bend: the robot turned towards the person's line, slowed down and was about to stop or had just stopped when the person,
  who does not look aside, walked into it at a slant.
- With 12 people the drives take 2 % longer than with the settings before, with somebody beside the robot all the time 14 %.
- One contact in five drives against none is too little to tell the settings apart with 12 people; the test with the person beside the robot does.
- Only the settings of Nav2 changed, so the SLAM node's memory and CPU were not judged again.

### The first run, with people around (2026-12-25)

`drop_moving` so far needed a map to locate the run in, so what people left in the very first run stayed until later runs looked through it. The first run now
keeps its latest scans of each place too and traces them through its own submaps before they are committed. One thing differs: a loop closure can move the whole
map while it is made. The kept scans are therefore first moved to where the finished run has them (`trajectory_optimized.tum`, by their time stamps).

In a first trial (exploration of 420 s, 12 people) people covered 5.6 % of the known free cells without it and 0.41 % with it. With nobody around 12 of 9344
occupied cells changed. It took 1.0 to 1.5 s of CPU time and did not raise the peak.

**Rule, written before the runs.** Five new first runs in real time, each exploring from an empty store for at most 420 s: three with 12 people (seeds 811 to 813),
two with nobody (814, 815). Each run gives both maps, as it was written before and after what moved was dropped, so that both come from the same drive.
Then one drive of eight goals with 12 people on each of the three maps made with people.

1. With people: at least 90 % of the occupied free cells (more than 0.5 m from walls) are gone, and at most 0.5 % of the known free cells stay occupied, in each run.
2. With nobody: at most 0.5 % of the occupied cells are lost, in each run.
3. The step takes at most 3 s of CPU time and raises the peak of the node by at most 10 MiB, in each run.
4. The three drives reach all goals without a collision with the world and with a pose error of at most 0.5 m.

**Result: fail on point 1 (one of three runs), pass on points 2 to 4.**

| first run | free cells occupied, before | after | gone | occupied cells before, after | CPU time |
| --- | --- | --- | --- | --- | --- |
| 811, 12 people | 5.93 % (1890) | 0.39 % (118) | 94 % | 9990, 8176 | 1.2 s |
| 812, 12 people | 7.61 % (2598) | 0.31 % (103) | 96 % | 10607, 8025 | 1.4 s |
| 813, 12 people | 8.62 % (2244) | **0.74 %** (183) | 92 % | 9926, 7841 | 0.9 s |
| 814, nobody | 0.02 % (5) | 0.01 % (4) | | 9199, 9196 | 1.6 s |
| 815, nobody | 0.02 % (6) | 0.01 % (5) | | 9081, 9069 | 1.6 s |

- *Peak.* The step did not raise the peak in any run (361 to 395 MiB, reached before it).
- *Next drives.* All reached 8 of 8 goals without a collision with the world or a contact. Pose error rmse 0.05 to 0.08 m, at most 0.14 m.
  After them 0.53 to 0.55 % of the known free cells were occupied. In the runs of 811 and 812 that is more than after the first run (the drives also mapped new
  places), so these traces do not go away by themselves within one drive.
- *What stays.* In run 813 most of the points left over were hit by one scan and looked through by three or fewer at their height, though other scans looked past the same
  place above or below. Looser conditions would take them, but also thin things that stand still, so they were left as they are.
- *Exploration.* With people around the robot covered 74 to 83 % of the building instead of 92 to 95 %; run 813 ended by itself after 372 s with 74 %. That is
  the explorer, not the map: `drop_moving` acts only once the run is over.

## Exploring among people (2026-12-25)

With 12 people walking about, the first run saw 74–83 % of the building in 420 s, against 92–95 %
with nobody; one run ended by itself at 74 %. Replaying the recorded drives through the explorer
showed why:

- **People stay in the explorer's grid.** Its cells count rays. Somebody close by takes hundreds
  of them, more than all the later rays that see through the place from farther away. At the end
  16–71 free cells of 0.5 m were still "occupied" (none without people); they closed passages, and
  once shut the robot off from three quarters of the known floor: "exploration done".
- **Navigation missed the first goal** when it was sent before Nav2 was ready, and the explorer
  waited 20 s, then dropped that goal for good. The same happened when Nav2 gave a goal up.
- **The slow zone also slowed the turn on the spot**, where the robot moves nowhere.

What changed (all off by default; `persistent:=true` in the simulation's launch file):

- `scan_votes`: every scan has one vote on a cell. In the replays (8 drives) the average number of
  people's cells fell from 11–41 to about 2, no passage stayed shut, and walls held within 1.5 %.
- `keyframe_period` 2 s (map while standing), `goal_resend_timeout` 3 s, `rejected_retries` 1.
- Nav2's slow zone is a small square while the robot does not drive (`velocity_polygon`).

Tried and dropped: letting old rays fade (better in some drives, worse in others); planning with
less clearance and waiting for a way out (not needed once the traces are gone).

In trials (seeds 811 and 813, used while developing) coverage went from 83 % and 74–81 % to 84 % and
87 %.

**Rule, written before the confirmation runs.** First runs of 420 s in `branches2`, old and new
settings side by side: seeds 821–824 with 12 people, 825–826 with nobody.

1. With people: mean coverage at least 5 points higher; no pair more than 2 points lower.
2. With people: no new run ends by itself below 85 %.
3. With nobody: no pair more than 3 points lower.
4. No collision, and not more contacts with people in total.
5. The explorer: CPU time at most 20 % more, peak memory at most 10 MB more. SLAM below 1 GiB.
6. Final map error (ATE) at most 0.1 m in every new run.

**First confirmation: failed (points 1 and 6).** No collisions or contacts in any run.

| seed | people | old: coverage | new: coverage | new: map error |
|---|---|---|---|---|
| 821 | 12 | 88.4 % | 83.8 % | 0.03 m |
| 822 | 12 | 93.6 % | 87.3 % | 0.03 m |
| 823 | 12 | 11.8 % (ended after 51 s) | 90.7 % | 0.04 m |
| 824 | 12 | 10.9 % (ended after 36 s) | 83.2 % | **0.82 m** |
| 825 | 0 | 93.0 % | 95.2 % | 0.03 m |
| 826 | 0 | 92.6 % | 94.0 % | 0.03 m |

1. Mean +35 points, all of it from the two old runs that gave up at once; 821 and 822 were 4.7
   and 6.3 points lower: **fail**.
2. No new run ended by itself below 85 %: pass.
3. Nobody: +2.2 and +1.5 points: pass.
4. Pass.
5. In the four pairs of equal length the explorer used −5 to +2 % CPU (about 5 s in 420 s) and
   37 MB either way; SLAM at most 364 MB: pass.
6. Seed 824: **fail**. The odometry slipped by 2 m between 85 and 95 s, in a long straight corridor
   with somebody about 1 m away. The explorer does not touch the odometry; whether the old settings
   would have slipped there too is unknown, as that run had already ended.

Why 821 and 822 got worse: with one vote per scan, somebody standing in the way *now* was outvoted
too and missing from `exploration_grid`, so Nav2 planned straight at people and waited in front of
them. A meeting lasted 6.1 s (median over 7 runs) against 2.8 s with the old settings. Now
`exploration_grid` also shows the obstacles of the last scan, at most 2 s old; the explorer's own
decisions do not use them. The same two seeds, driven again: 92.6 % and 95.7 %, which is a trial, not
a confirmation. Also fixed: a goal chosen before the first `/clock` message timed out at once.

**Second rule, written before the runs:** the same six points, on seeds 831–834 with 12 people and
835–836 with nobody.

**Second confirmation: failed (point 1).** Again no collisions or contacts.

| seed | people | old: coverage | new: coverage | old / new: standing still |
|---|---|---|---|---|
| 831 | 12 | 94.0 % | 90.3 % | 42 / 22 s |
| 832 | 12 | 94.0 % | 92.6 % | 56 / 24 s |
| 833 | 12 | 82.2 % | 89.5 % | 64 / 24 s |
| 834 | 12 | 80.7 % | 81.8 % | 66 / 44 s |
| 835 | 0 | 87.2 % | 93.8 % (done after 382 s) | 72 / 5 s |
| 836 | 0 | 97.5 % | 95.1 % (done after 359 s) | 23 / 4 s |

1. Mean 88.6 % against 87.7 %, +0.8 points where 5 were asked for, and seed 831 3.6 points lower:
   **fail**.
2. Pass. 3. +6.6 and −2.4 points: pass. 4. Pass.
5. Explorer CPU −14 to +4 %, 37 MB either way; SLAM at most 356 MB: pass.
6. At most 0.031 m: pass. The slip of seed 824 did not come back in these six runs; it is not fixed.

What this supports: when neither run gives up, 420 s cover about as much with either setting, and the
order in which places are visited changes a run by several points. The robot stands still half as
long with people (28 s against 57 s on average), but that did not turn into clearly more floor. What
the new settings do prevent is giving up early: with 12 people 2 of the 8 old confirmation runs ended
by themselves within a minute at 11–12 %, none of the 8 new ones did (the first 4 of those without the
last scan in the grid); the lowest new result was 81.8 %. The options stay off by default.

## People who keep the robot's pace (2026-12-25)

The slip of seed 824: for 5 s the robot drove along a 62 m long, 4 m wide corridor while several of
the twelve people walked its way at its speed, one 1.2 m behind and others 6 to 15 m ahead. Along such
a corridor little else tells how far the robot has come, so the odometry took their pace for its own
standstill: it advanced 0.3 m/s instead of 1 and ended 2.2 m short. Replayed offline without the
points on people it stays within 0.26 m. The drive slips again in 7 of 8 replays with other sensor
noise and shifted people (2.3 to 4.4 m). A larger `min_range`, the degeneracy settings or removing any
one of the people do not help, and the kinematic velocity gate and blend diverge on this drive.

`ignore_walking` (off by default): compact clusters (at most 1.3 m wide) are followed from scan to
scan in the odometry frame; one that moved steadily for a second counts as walking for as long as it
is followed, and its points do not reach the odometry. Nav2 still gets them.

What was tried, on the drives it was developed on: the eight replays end up with at most 0.19 to
0.54 m of error. In the first 150 s of six other drives (two without people) the largest error is
0.14 to 0.20 m, against 0.16 to 0.23 m without the option. It takes 0.45 ms per scan (the odometry
itself 6 to 8 ms). A first version took the points out of the message. A scan whose first points were
gone then no longer started at its header's time and was refused, 54 of them in one drive; the points are now made
invalid instead.

**Rule, written before the runs:**

- (a) Eight new replays of that stretch: sensor seeds 21–28, each person's path shifted by up to
  0.3 m.
- (b) First runs that explore, 420 s, persistent explorer, `drop_moving`: 12 people, seeds 841–844, and
  nobody, seed 845, each with the option off and on.

It passes if all of these hold:

1. (a) With the option the largest error is at most 0.6 m in each replay. The replays that slip
   (more than 1 m) without it are reported; if fewer than three do, (a) says nothing.
2. (b) With the option the final map's trajectory error is at most 0.10 m in each run, and no scan is
   refused.
3. (b) No collisions, and with the option no more contacts by the robot in total than without: people
   must stay visible to Nav2.
4. (b) Nobody: coverage with the option at most 5 points lower than without.
5. (b) SLAM's CPU time per second driven is on average at most 5 % higher and its memory peak at
   most 5 % higher with the option.

**Confirmation: failed (point 1, by one replay).**

(a) Largest odometry error in each replay:

| seed | 21 | 22 | 23 | 24 | 25 | 26 | 27 | 28 |
|---|---|---|---|---|---|---|---|---|
| off | 2.53 m | 2.87 m | 2.96 m | 2.78 m | 3.25 m | 3.70 m | 3.95 m | 2.45 m |
| on | 0.22 m | 0.23 m | 0.43 m | 0.31 m | **0.91 m** | 0.20 m | 0.32 m | 0.23 m |

(b) First runs, off / on:

| seed | people | coverage | trajectory error | SLAM CPU per second | SLAM memory peak |
|---|---|---|---|---|---|
| 841 | 12 | 92.0 / 93.7 % | 0.028 / 0.025 m | 0.329 / 0.351 s | 367 / 358 MB |
| 842 | 12 | 94.0 / 91.4 % | 0.032 / 0.029 m | 0.308 / 0.308 s | 311 / 347 MB |
| 843 | 12 | 83.7 / 90.9 % | 0.031 / 0.033 m | 0.304 / 0.293 s | 348 / 323 MB |
| 844 | 12 | 89.5 / 88.6 % | 0.031 / 0.038 m | 0.306 / 0.296 s | 326 / 297 MB |
| 845 | 0 | 92.3 / 90.9 % | 0.026 / 0.027 m | 0.341 / 0.325 s | 316 / 307 MB |

1. All eight slip without the option; with it seven stay within 0.43 m and seed 25 reaches 0.91 m:
   **fail**. With every point within 0.6 m of a person taken out by the simulator's truth, seed 25
   also reaches 0.91 m. That rest does not come from the people the filter misses; the corridor itself
   tells the odometry too little there.
2. At most 0.038 m, no scan refused: pass.
3. No collisions and no contacts, with or without: pass.
4. Nobody: 1.4 points lower: pass.
5. CPU −0.9 % on average (−4.7 to +6.7 %): pass. For memory the rule did not say whether it meant each
   pair. The mean peak is 2 % lower and the highest one too, but seed 842 is 11 % higher; read pair by
   pair it **fails**. The peaks differ by as much between runs with the same settings.

What this supports: the option turns slips of 2.5 to 4 m into 0.2 to 0.9 m and did no harm in five
runs. None of the four runs with people slipped without it, so (b) does not show that it helps a whole
run. All replays are of one stretch of one drive. The option stays off by default.

## What is left in the corridor (2026-12-25)

The 0.91 m of replay 25 build up while the robot stands and turns: it stops at x = 19.4 m and the
estimate slides on by 0.6 m. The odometry predicts each scan with the speed between the last two
registered poses. Noise along the corridor becomes a speed of 0.2 to 0.4 m/s, the corridor hardly
corrects it, and the next prediction carries it on, although the accelerometer shows no such change.
Changing the registration's settings (14 tried) makes some replays better and others worse.

RKO-LIO's existing `inertial_window` (off by default) fits the speed to the last 10 s of registered
poses and IMU data. With its default values and `ignore_walking`, ten replays (three seen before, seven new)
stay within 0.17 to 0.23 m; without it, within 0.17 to 0.97 m. Without `ignore_walking` it is not
enough: 1.7 to 2.3 m. On six other drives (150 s) the largest error changes by at most 0.01 m.

It took 4 ms per scan, half as much again as the odometry, because it solved about 300 unknowns as a
dense system. Block elimination gives the same numbers (differences below 1e-15) in 0.15 instead of
2.2 ms per solve. That change is rsasaki0109/rko_lio#63.

**Rule, written before the runs**, `ignore_walking` on in every run, `inertial_window` off and on, with
the faster solver:

- (a) Eight new replays of the stretch, sensor seeds 41–48, paths shifted by up to 0.3 m.
- (b) Five whole drives (841–845 without `ignore_walking`), replayed with sensor seeds 51–55.
- (c) First runs that explore, 420 s, as before: 12 people, seeds 851–854, and nobody, seed 855.

It passes if all of these hold:

1. (a) With the window the largest error is at most 0.4 m in each replay.
2. (b) With the window the largest error of each drive is at most 0.05 m higher than without.
3. (c) With the window the final map's trajectory error is at most 0.10 m in each run, and there are no
   collisions and no more contacts in total than without.
4. (c) SLAM's CPU time per second driven, averaged over the five runs, is at most 3 % higher, and the
   mean memory peak at most 5 % higher.

**Confirmation: failed (point 1 by one replay, and the CPU part of point 4).**

(a) Largest error in each replay:

| seed | 41 | 42 | 43 | 44 | 45 | 46 | 47 | 48 |
|---|---|---|---|---|---|---|---|---|
| window off | 0.20 m | 0.21 m | 0.23 m | 0.19 m | 0.20 m | 0.37 m | 0.26 m | 1.52 m |
| window on | 0.17 m | 0.22 m | **0.48 m** | 0.19 m | 0.32 m | 0.36 m | 0.26 m | 0.20 m |

(b) Largest error of the whole drives, seeds 51–55: off 0.12, 0.14, 0.18, 0.16, 0.18 m; on 0.12, 0.14,
0.16, 0.15, 0.17 m.

(c) First runs, off / on:

| seed | people | coverage | trajectory error | SLAM CPU per second | SLAM memory peak |
|---|---|---|---|---|---|
| 851 | 12 | 95.1 / 84.7 % | 0.029 / 0.026 m | 0.345 / 0.358 s | 298 / 323 MB |
| 852 | 12 | 91.6 / 92.3 % | 0.029 / 0.032 m | 0.370 / 0.398 s | 337 / 327 MB |
| 853 | 12 | 91.4 / 93.3 % | 0.032 / 0.032 m | 0.352 / 0.348 s | 289 / 317 MB |
| 854 | 12 | 93.7 / 88.0 % | 0.029 / 0.033 m | 0.337 / 0.312 s | 347 / 349 MB |
| 855 | 0 | 94.2 / 95.0 % | 0.029 / 0.024 m | 0.334 / 0.398 s | 319 / 320 MB |

1. Seed 43 reaches 0.48 m where 0.4 m was the limit: **fail**. The worst error falls from 1.52 to
   0.48 m, but seeds 43 and 45 are worse with the window.
2. At most 0.01 m higher: pass.
3. At most 0.033 m, no collisions and no contacts: pass.
4. CPU per second +4.3 % where 3 % was the limit: **fail**. Two runs with the window explored
   everything early and spread the work at the end over fewer seconds; the CPU time in total is 1.3 %
   higher. Memory +2.9 %: pass.

Coverage was not part of the rule: it is 2.7 points lower on average with the window, and 10 points
lower on seed 851. The same settings differ by that much from run to run, so five pairs do not tell
whether the window has a part in it.

What this supports: over all 18 replays with `ignore_walking`, three exceed 0.6 m without the
window and none with it (0.17 to 0.48 m). It removes the rare large slide, not the small ones, and
nothing here shows a better whole run. It stays off by default.

## Where the node's CPU time goes (2026-12-25)

An exploring run of 200 s among 12 people (seed 841) took 63.9 s of CPU time in the node, on a desktop CPU with 4 cores. By thread:

| thread | before | new defaults | with both options |
|---|---|---|---|
| receiving messages (rclpy) | 22.6 s | 16.9 s | 4.8 s |
| the session (odometry, map, publishing) | 20.6 s | 22.1 s | 26.2 s |
| the odometry's three helper threads | 15.6 s | 10.2 s | – |
| whole process | 63.9 s | 52.4 s | 34.4 s |

One run each, on different routes. Which thread is which was read from a profile.

- *Receiving.* 200 IMU messages a second woke rclpy's executor and then the session's thread, one by one. rclpy
  rebuilds its list of everything it waits for each time. The IMU messages are now read in C++ (1.3 µs each) and
  held until a scan needs them; while a scan waits they still pass at once. `events_executor` uses rclpy's
  executor in C++.
- *Odometry.* It shares each scan of about 12,000 points among all cores, in pieces so small that sharing costs
  more than it saves: 12 ms of CPU time per scan with four threads, 6.4 ms with one (`odometry_threads: 1`).

What is left is half registration, a fifth the scans kept for later runs to find their place, and many small parts.

**Rule, written before the runs.** *Before* is the node of develop (0a05d4ac), *new* this version with its defaults, *low* with
`odometry_threads: 1` and `events_executor: true`. `ignore_walking` on in all.

- (a) Five whole drives (841–845 without `ignore_walking`), replayed with sensor seeds 61–65, odometry with one thread and
  with all.
- (b) First runs that explore, 420 s: 12 people, seeds 861–863, and nobody, seed 864, each with *before*, *new* and *low*.

It passes if all of these hold:

1. (a) The poses are identical to the last bit.
2. (b) CPU time per second driven, averaged over the four: *new* at most 0.95 times *before*, *low* at most 0.65 times.
3. (b) From a scan's arrival to its odometry at a listener: the median of *new* and of *low* at most 5 ms above *before*, the 99th
   percentile at most 20 ms above.
4. (b) No collisions; final map's trajectory error at most 0.10 m; no scan refused or dropped, in *new* and *low*.
5. (b) Mean memory peak of *new* and *low* at most 5 % above *before*.

**Confirmation: passed.** One of the twelve runs had to be repeated: in seed 861, *new*, Nav2 did not start and the robot never
moved. Its local costmap began to wait for a transform before the first `/clock` message, and the jump of
the clock used up the waiting time. The SLAM node was not involved; one of about 170 earlier runs had failed in the same way. The
failed run (0.209 s per second, 176 MB) is not counted, the repeated one is.

(a) 20,310 scans in five drives: the poses are identical to the last bit. The odometry's CPU time fell by 24 to 45 %.

(b) *before* / *new* / *low*, finishing included in the CPU time:

| seed | people | CPU per second | memory peak | scan to odometry, median | 99th percentile | trajectory error |
|---|---|---|---|---|---|---|
| 861 | 12 | 0.351 / 0.309 / 0.222 s | 290 / 317 / 306 MB | 17.7 / 16.1 / 12.5 ms | 128 / 130 / 124 ms | 0.029 / 0.026 / 0.027 m |
| 862 | 12 | 0.353 / 0.296 / 0.219 s | 286 / 325 / 326 MB | 17.6 / 14.5 / 12.6 ms | 129 / 125 / 127 ms | 0.029 / 0.026 / 0.026 m |
| 863 | 12 | 0.308 / 0.310 / 0.198 s | 334 / 304 / 289 MB | 17.3 / 18.0 / 11.2 ms | 127 / 128 / 122 ms | 0.026 / 0.027 / 0.030 m |
| 864 | 0 | 0.343 / 0.338 / 0.228 s | 334 / 322 / 319 MB | 17.5 / 19.1 / 13.4 ms | 129 / 132 / 123 ms | 0.024 / 0.025 / 0.025 m |

1. Pass.
2. *New* 0.92 times *before* (0.95 allowed), *low* 0.64 times (0.65 allowed): pass, both by little. For *new* the saving is not
   steady: within 2 % either way in seeds 863 and 864, 12 to 16 % in the other two.
3. Median −0.6 and −5.1 ms, 99th percentile +0.6 and −4.4 ms on average: pass. The slowest single scan took 408 ms with *low* (seed 861)
   and at most 162 ms otherwise. The high percentiles come from the simulator, which sends IMU messages in bursts of 100 ms: a scan
   whose last points need the next sample waits for the next burst.
4. No collisions, at most 0.030 m, no scan refused and none reported as dropped: pass.
5. Memory +1.9 and −0.4 %: pass.

The options stay off by default: `events_executor` rests on a part of rclpy that is called experimental, and one odometry thread has
only been tried with scans of about 12,000 points. Nothing here was measured on an edge device.

**The scan that took 408 ms** (2026-12-25, looked into afterwards). The likely cause is the test computer, not the new options. Two
runs shared its four cores, and 25 s into that run the next one started beside it. Only totals had been kept, so
the scan itself cannot be placed in time. Repeated with a time stamp at every step:

| runs | settings | slowest scan |
|---|---|---|
| four of 420 s, started together in pairs | three *low*, one with `events_executor` only | 138–162 ms |
| 420 s, seven others starting and ending beside it | *low* | 234 ms |
| 140 s, six others starting and ending beside it | *low* | 180 ms |
| 140 s, the same | *new* | 263 ms |
| 140 s, the same | *before* | 203 ms |

- In the three short runs the slowest scan always came about a second after another run had started, also with the old node. The
  simulator then sent its next scan up to 0.2 s late (0.34 s in the longer run).
- About one scan in ten ends after the last IMU message that came with it and waits for the next burst of the simulator. When
  the simulator is late, so is that scan. A real IMU sends every 5 ms, so there this wait is short.
- In the 234 ms scan, 178 ms were this wait. The rest was the node not getting a core: 54 ms for a step that took 16 ms of CPU time.
- IMU messages were not held back in any of the slow scans looked at: they passed at once while a scan waited.

408 ms was not reached again. Nothing in the node was changed. A robot whose computer is loaded by other programs will see such
delays too.

## CPU time on a stored map, and Nav2's share (rule written 2026-12-25, before the runs)

The measurements above are of first runs. The first of the fifteen drives above (eight goals, 331 s, nobody about), on the stored map, all store options and
`ignore_walking` on, one run each:

| | SLAM, CPU per second | Nav2, CPU per second | Nav2, highest PSS (sum of the processes) |
|---|---|---|---|
| defaults | 0.336 s | 0.239 s | 181 MB |
| `odometry_threads: 1`, `events_executor` | 0.239 s | 0.243 s | 166 MB |
| the same, Nav2 in one process | 0.231 s | 0.169 s | 138 MB |
| the same, and the BT navigator's loop at 100 instead of 10 ms | 0.229 s | 0.129 s | 142 MB |

A run on a stored map costs SLAM about as much as a first run (0.22 s with both options), and the profile shows nothing large that belongs
to the stored map. So Nav2, with six processes, is now as large as SLAM. Two launch arguments of `closed_loop.launch.py`, off by default:

- `nav2_composed:=true` loads all of Nav2 into one process (`component_container_isolated`). A crash of one part then takes the others,
  the collision monitor included, with it.
- `bt_loop_ms:=100` runs the behaviour tree 10 instead of 100 times a second. It decides when to plan again and what to do when
  something fails. The controller and the collision monitor keep their own rates.

**Rule.** Drives 2, 3 and 4 of the fifteen with 12 people and drive 5 with nobody, each on a fresh copy of the store of the first run, with
both SLAM options. A: Nav2 as before, B: `nav2_composed:=true bt_loop_ms:=100`; A and B of a drive side by side. It passes if

1. B reaches at least as many of the goals as A, without a collision with the world, and with no more contacts with people, over the four drives,
2. Nav2's CPU time per second driven is in B on average at most 0.6 times A's,
3. the highest PSS of Nav2 is in B on average not above A's,
4. the drives take in B on average at most 5 % longer,
5. in B the pose is never more than 0.5 m off, its rmse on average at most 0.05 m above A's, and SLAM's CPU time per second at most 5 % above A's.

**Confirmation: passed.** A / B:

| drive | people | goals reached | time | Nav2, CPU per second | Nav2, highest PSS | pose rmse | SLAM, CPU per second |
|---|---|---|---|---|---|---|---|
| 2 | 12 | 8 / 8 | 477 / 453 s | 0.236 / 0.127 s | 169 / 150 MB | 0.179 / 0.183 m | 0.218 / 0.218 s |
| 3 | 12 | 8 / 8 | 392 / 412 s | 0.245 / 0.131 s | 155 / 166 MB | 0.134 / 0.124 m | 0.217 / 0.220 s |
| 4 | 12 | 8 / 8 | 462 / 475 s | 0.261 / 0.141 s | 156 / 149 MB | 0.170 / 0.172 m | 0.250 / 0.234 s |
| 5 | 0 | 8 / 8 | 348 / 350 s | 0.247 / 0.131 s | 155 / 149 MB | 0.174 / 0.182 m | 0.221 / 0.222 s |

1. All goals, no collision, no contact, in A and B: pass.
2. 0.54 times A (0.6 allowed): pass.
3. 153 against 159 MB, −3 %: pass. It is higher in one of the four drives, so one process saves CPU time, not much memory. (The table before the
   rule adds up each process's own peak, this one takes the highest sum at one time.)
4. +0.6 % on average (−5 to +5 %): pass.
5. At most 0.44 m off, rmse the same within 1 mm on average, SLAM's CPU time −1 %: pass.

Together SLAM and Nav2 take about 0.36 s of CPU time per second here, against 0.58 s in the one run with none of the four settings. Both on a desktop
CPU; nothing was measured on an edge device.

## Two hours with the four settings (rule written 2026-12-25, before the run)

So far `events_executor` and `odometry_threads: 1` of the node and `nav2_composed` and `bt_loop_ms:=100` of Nav2 ran for eight minutes at most. Now
the two-hour run of "The whole stack with Nav2 again" with the same command, world, store and five store options, and the four settings
on: laps of five goals for 7,200 simulated seconds at twice real time, nobody about, then the session is added. One run, alone on the PC. *Earlier* is
that section's run, on another version of the code. It passes if

1. nothing ends early: the node, the process with Nav2 and the drive run to the end, no message is reported as an error by the node, and the session
   is added to the store,
2. every goal is reached without a collision, no scan is refused or dropped,
3. the pose in the map is within 0.5 m of the truth at its own stamp, its rmse at most 0.12 m, and the newest pose that a separate process has
   received is never more than 0.5 simulated seconds old,
4. node and Nav2 together stay below 459 MiB (PSS, earlier) and the node's own peak at most 20 MiB above 359 MiB,
5. the mean RSS of the node in the last ten minutes is at most 30 MiB above that around half time, and that of the process with Nav2 at most 10 MiB,
6. the CPU time per simulated second is at most 0.75 times the earlier 0.345 s for the node while driving. That of Nav2 in the last quarter is
   at most 1.1 times that in the second quarter, and the node's too.

**Result: fail, on memory.** 6,862 m in 7,224 simulated seconds, one run.

| | earlier | with the four settings |
|---|---|---|
| node + Nav2, PSS at most | 459 MiB | **490 MiB** |
| of it the node, at most | 316 MiB | 348 MiB |
| node's own peak (kernel, RSS) | 359 MiB | **384 MiB** |
| node, mean RSS of the last ten simulated minutes against half time | +23 MiB | **+32 MiB** |
| Nav2, the same (PSS earlier, RSS now) | +3 MiB | -6 MiB |
| node's CPU per simulated second, driving | 0.345 s | 0.228 s |
| Nav2's CPU per simulated second | not compared | 0.085 s |
| goals, collisions | 250 of 250, none | 240 of 240, none |
| pose in the map, at its own stamp | 0.19 m at most, 0.116 m rmse | 0.23 m at most, 0.117 m rmse |
| pose's age at most (separate process) | not measured | 0.3 s |

1. Pass: the drive and both processes ran to the end, the node reported no error, the session was added. But the process with Nav2 did not stop
   when told to, see below.
2. Pass. 3. Pass. (The earlier pose errors are those of this run's script; that section gives 0.21 and 0.097 m.)
4. **Fail**, both parts: 490 MiB against 459, and 25 MiB above the earlier peak where 20 were allowed.
5. **Fail** for the node: +32 MiB where 30 were allowed (+30 with ten minutes of wall time; simulated minutes are what the rule means). Pass for Nav2.
6. Pass: 0.66 times the earlier CPU time, last quarter against second 1.04 (node) and 1.05 (Nav2).

- *The cause of the extra memory is not known.* The two runs differ in the four settings and in the version of the code, so it can be either, or the
  spread between runs: the node's highest PSS in runs of seven minutes with equal settings differed by up to 60 MiB. The executor alone does
  not leak: 290,000 IMU messages, 2,900 clouds and as many timer calls left its RSS where it was. The run is still far below 1 GiB.
- *Nav2 at shutdown.* In all eight runs with Nav2 in one process looked at (this one included), it ignored SIGINT and SIGTERM and launch killed it
  after 15 s. That is after the drive, and the SLAM node ends cleanly. With separate processes the lifecycle manager was killed in the same
  way in the four runs looked at, and the collision monitor crashed (segmentation fault). See below.
- Not measured on a Jetson or a robot.

**Why Nav2 did not stop.** The collision monitor waits for transforms in simulated time. The bridge had exited by then, `/clock` stood still, and the wait
never ended; the lifecycle manager waited for the collision monitor. It is the simulation's, a robot's clock does not stop. Asking the lifecycle
manager to shut Nav2 down after the bridge's exit did not help, for the same reason. Now `sim_bridge.py` asks it before it exits and lets `/clock`
run meanwhile. Nav2 was down within 2 s in the two runs timed, and with separate processes all of them ended cleanly (one run). In one process
nothing is killed any more, but the container crashes (segmentation fault, three of three runs) when it deletes the servers that are already shut
down, in `rclcpp_lifecycle`'s destructor. That is in the installed ROS packages, after everything has been saved, and is left as it is.

**Where the extra memory comes from: rule, written before the run.** The same two hours with the code of the failed run (plus the shutdown change
above) and the four settings off. If the node's own peak is at least 374 MiB, the settings are not what adds the memory; if it is at most 366 MiB, they
probably are; between the two it stays open. One run cannot tell a difference from the spread between runs, so a second
pair would be needed before anything is changed for it. The failed result above stands either way.

**Result: the settings are not what adds the memory.** 245 of 245 goals, no collision, 7,216 simulated seconds.

| | earlier code, settings off | this code, off | this code, on |
|---|---|---|---|
| node's own peak (kernel, RSS) | 359 MiB | 387 MiB | 384 MiB |
| node, last ten simulated minutes against half time | +23 MiB | +37 MiB | +32 MiB |
| Nav2, PSS at most | 143 MiB | 169 MiB | 163 MiB |
| node + Nav2, PSS at most | 459 MiB | 519 MiB | 490 MiB |
| CPU per simulated second, node driving + Nav2 | not compared | 0.356 + 0.164 s | 0.228 + 0.085 s |
| pose in the map: at most, rmse | 0.19, 0.116 m | 0.29, 0.131 m | 0.23, 0.117 m |

- With the same code the settings save CPU time (40 % for the node and Nav2 together) and 29 MiB of the two together; the node alone needs the same.
- This was first read as "most likely the code changes between the runs". That was wrong, see the next part. Nav2's collision monitor was added
  since the earlier run too, which counts for Nav2's share.
- One run each. The pose's rmse with the settings off is above the 0.12 m of the rule for the run with them on; whether that is more than spread is open.
- With the shutdown change all of Nav2's processes ended by themselves, after two hours as well.

**Which code change it is: none that could be found (2026-12-26).** Four comparisons of the earlier code (that of the 359 MiB run) with the
present one, two hours of a recorded drive each. In each comparison all versions got the same sensor data. RSS is the mean of the last eighth of the run.

| comparison | earlier code | present code |
|---|---|---|
| core alone, replayed drive | 286 MiB | 289 MiB |
| core alone on a thread of its own, drive of the failed run | 280 MiB | 288 MiB |
| the real nodes on one simulated sensor, no Nav2, drive of the failed run | 311 MiB, 357 at most | 305 MiB, 355 at most |
| the real nodes listening beside a new run with Nav2 | 298 MiB, 327 at most | 313 MiB, 358 at most |

- The sign of the difference changes from one comparison to the next, so there is no steady one.
- In the last comparison the node that drove with Nav2 ran the code of the failed run with the four settings. Its own peak was 362 MiB, with
  Nav2 452 MiB, and it grew by 18 MiB: the 384 and 387 MiB did not come back, and being connected to Nav2 made no difference (311 against 313 MiB).
- So runs with the same code differ by about 25 MiB in the node's peak, and the limits of the rule above (20 MiB above *one* earlier run) were
  narrower than that. The failed result stands; the new run was made to find the cause and is not a repetition under the rule (two more nodes ran beside
  it, and its pose rmse was 0.127 m).
- The heap in use is the same in both versions (92 MiB at the end). The rest is freed memory that glibc keeps in pieces, one arena per thread.

**One arena for all threads: rule, written before the run.** In the third comparison a fourth node ran with `MALLOC_ARENA_MAX=1`: 293 MiB against 305,
342 at most against 355, CPU time +2 %. That is one run, and the spread is as large. So: four nodes with the present code and settings on one
simulated sensor, two with the variable and two without, on another recorded two-hour drive (that of the run with the settings off). It counts as
a saving if both nodes with the variable are at least 5 MiB below both without in the mean RSS of the last eighth, their mean by at least 8 MiB,
and their CPU time is at most 1.05 times the others'. Otherwise nothing is changed.

**Result: pass.** 7,200 simulated seconds, the same number of poses from all four nodes, no errors.

| | without | without | one arena | one arena |
|---|---|---|---|---|
| mean RSS, last eighth | 308.3 MiB | 308.1 MiB | 292.4 MiB | 286.7 MiB |
| RSS at most | 356 MiB | 346 MiB | 339 MiB | 331 MiB |
| CPU time | 1,602 s | 1,593 s | 1,624 s | 1,623 s |

The higher of the two with one arena is 16 MiB below the lower of the two without, the means differ by 19 MiB, and the CPU time by 1.6 %. It is the
launch argument `malloc_arenas:=1`, off by default. It does not explain or remove the spread between runs, and it was not measured with Nav2 connected, while a run is
finished, or on a Jetson or a robot. An older note in this file says that `MALLOC_ARENA_MAX=2` changes nothing; that was
before the node had its present threads and with another program.

Three minutes with Nav2 and the option, session added at the end, worked (one run, too short to say anything about memory). On the way the package's own
`lifelong.launch.py` turned out not to start at all on ROS 2 Jazzy; all runs here used the simulation's launch file. It is fixed, with a test.

**One arena with Nav2, and while finishing: rule, written before the run (2026-12-26).** The two-hour command of the failed run, with `malloc_arenas:=1` and
up to 7,400 simulated seconds, so that the last lap can end. Three more nodes with the same settings listen to the same sensors: two without the option and one with it. Nav2 is
connected to the first node only. When the drive is over the first node adds its session, then the other three do, one after another. The option passes if

1. both nodes with it are at least 5 MiB below both without in the mean RSS of the last eighth of the drive, and their mean by at least 8 MiB,
2. their mean CPU time for the drive is at most 1.05 times the others',
3. the peak of the listening node with it while it finishes is at most 5 MiB above the lower of the two without,
4. all four sessions are added; every goal is reached without a collision, and the first node's pose is within 0.5 m of the truth at its own stamp.

The peak of the first node and that of node and Nav2 together are reported beside the earlier limits (379 and 459 MiB), but not judged: single runs
differ by more than the option saves. The core is the build of the earlier runs, without the later change of RKO-LIO's twist covariance.

**Result: pass.** 7,226 simulated seconds; the exploration ended by itself. The first node drove with Nav2, the other three listened.

| | without, listening | without, listening | one arena, listening | one arena, with Nav2 |
|---|---|---|---|---|
| mean RSS, last eighth | 308.9 MiB | 307.5 MiB | 292.1 MiB | 294.7 MiB |
| RSS at most, sampled every 3 s | 358 MiB | 358 MiB | 338 MiB | 339 MiB |
| CPU time for the drive | 1,422 s | 1,422 s | 1,448 s | 1,524 s |
| peak while finishing | 335.6 MiB | 335.7 MiB | 324.5 MiB | not measured apart |

1. The higher of the two with one arena is 12.8 MiB below the lower of the two without; the means differ by 14.8 MiB.
2. CPU time is 1.045 times the others' on average, close to the limit of 1.05. The listening node with one arena, the like-for-like comparison, took 1.9 % more. The node with
   Nav2 took 7.2 % more, but it also serves Nav2, and no node without the option did that in this run, so the two causes cannot be told apart.
   For scale: the node with Nav2 in the last two-hour run without the option took about 1,564 s, against 1,530 s here at the same point (another run).
3. While finishing, one arena needs 11 MiB less, and as long (11 s each).
4. All four sessions were added, 240 of 240 goals reached, no collisions, pose within 0.205 m of the truth at its own stamp (rmse 0.125 m).

Reported, not judged: the first node's peak was 343 MiB, finishing included (379 allowed earlier), and 436 MiB together with Nav2 (459). The first node grew by 27 MiB over
the second half, more than the 18 MiB of the last run without the option: one arena lowers the level, not the growth. Nav2's container again crashed
at exit, after the run had ended (known, in the installed packages). One simulated run on a desktop CPU; not measured on a Jetson or a robot. The option stays off by default.

**What still grows (2026-12-26).** The drive of the run with Nav2 was replayed through `Session` without ROS (7,200 simulated seconds, one arena, the build of that run), once as it is
and once with jemalloc's heap profile, written every minute. The rates are straight-line fits from 20 minutes on.

| live heap | MiB per hour |
|---|---|
| every scan's live pose, 200 bytes (`PoseLog` in `live.py`) | 7.5 |
| every scan's pose in RKO-LIO (`poses_with_timestamps`) | 4.0 |
| a record of every submap, also of those that left the map (`SubmapRecord`) | 2.6 |
| RKO-LIO's local map | 1.7 |
| small Python objects, not looked into | 1.3 |
| the rest (loop search, graph, other) | -0.6 |
| all | 16.5 |

- The live heap of the unprofiled replay grew by 15.5 MiB per hour and its RSS by 17.3. So what grows is memory in use, mostly not pieces glibc keeps, and that is why one arena
  did not change it.
- 70 % is poses, which are only read when the session is finished (apart from the first and the latest ones). They grow with the time driven, also when the robot stands still or repeats a lap.
  Writing them to a file while driving would take them out of memory. Not done yet.
- The real nodes' RSS grew faster over the same drive: 21 to 25 MiB per hour with the fits from 20 minutes on, 18 to 24 over the second hour. The 4 to 8 MiB more were not attributed.
- At 25 MiB per hour, 24 hours would add about 600 MiB. That is an extrapolation, not a measurement.

**The live poses in a file: rule, written before the run.** With `spill_clouds`, which the node always sets, `PoseLog` now keeps its latest 1,024 poses in memory and writes the ones before to a temporary
file without a name in the output directory, on a thread of its own. What cannot be written stays in memory. Only Python changes; RKO-LIO still keeps its two lists.
Four real nodes without Nav2 on one simulated sensor, the drive of the run with Nav2, 7,200 simulated seconds, all with one arena: two with the change (A, B) and two without. Then each is finished in turn. The change stays if

1. the RSS of both nodes with it grows at least 4 MiB per hour slower than that of both without (straight-line fits from 20 minutes on; expected: 7.5),
2. the mean RSS of the last eighth is lower by at least 8 MiB on average (expected: about 14),
3. the CPU time for the drive is at most 1.02 times the others' on average,
4. the peak while finishing is on average not higher,
5. all four sessions are added, no scan is dropped, and each `trajectory_live.tum` has a pose for every live pose the node reports.

Besides: a replay of 5 minutes with the loop search in line gives byte-identical trajectories with and without it.

**Result (2026-12-26): pass, the change stays.** MiB unless stated; one run of four nodes, on a 4-core x86 machine:

| | without, A | without, B | with, A | with, B |
| --- | --- | --- | --- | --- |
| RSS growth from 20 minutes on, per hour | 30.0 | 25.8 | 19.0 | 16.6 |
| mean RSS, last eighth of the drive | 297.8 | 290.7 | 279.9 | 275.8 |
| highest RSS until the node was told to finish | 356.9 | 358.5 | 343.6 | 342.2 |
| CPU time for the drive, s | 1,586 | 1,586 | 1,590 | 1,581 |
| peak while finishing | 356.1 | 340.5 | 321.3 | 318.2 |

1. The closest pair is 6.8 MiB per hour apart, the means 10.1 (at least 4 asked, 7.5 expected). Two equal nodes differ by up to 4, so the
   surplus over 7.5 says nothing.
2. 16.4 MiB less on average (at least 8 asked).
3. CPU time 0.999 times the others'.
4. The peak while finishing is 28.6 MiB lower on average. The lower level at the end of the drive accounts for about 16 of these; the rest is not explained.
5. All four sessions were added, no scan was dropped, and each `trajectory_live.tum` has the 71,999 poses its node reports.

The live trajectories of the four are not identical: any two differ at 1,094 to 1,232 of the 71,999 poses, in stretches of at most 6 scans, two
nodes without the change as much as one with and one without. These look like corrections that reach the odometry a few scans earlier or
later. The largest difference is 0.11 m between the two without, 0.19 m between the two with, and 0.33 m across. The pose graphs are identical,
and so are the replays with the loop search in line.

The node still grows by 17 to 19 MiB per hour. Known parts: RKO-LIO's two pose lists (4.0) and the records of submaps (2.6). Not measured on a
Jetson or a robot, and not with Nav2 connected.

**RKO-LIO's poses.** Correction: the second list is empty unless `output_filter_position_sigma` is set, and the configuration of these runs does not set it. The 4.0 are one list, partly
the room a growing vector keeps in reserve. With `spill_clouds`, `Session` now lets RKO-LIO write `odometry_tum.txt` while driving, 1,024 poses at a time, and drop them from memory
(`OfflineDriver::stream_tum`, [rsasaki0109/rko_lio#65](https://github.com/rsasaki0109/rko_lio/pull/65)). What cannot be written stays in memory, and with `enable_kidnap_relocalization`, which searches every pose, all stay.

Measured with RKO-LIO alone, 72,000 scans of a synthetic room (two hours at 10 Hz), one thread, one run each. The trajectory files are byte-identical.

| | RSS after 12,000 scans | RSS after 72,000 scans | CPU time |
| --- | --- | --- | --- |
| all poses in memory | 6.5 MiB | 11.1 MiB | 16.8 s |
| written on the way | 5.6 MiB | 5.7 MiB | 15.3 s |

So about 2.8 MiB of RSS per hour, less than the 4.0 of heap, because the reserve is not touched. The CPU times differ by no more than the spread between such runs. Not measured in the lifelong node.

**The records of submaps that left the map.** Every submap keeps a `SubmapRecord`, also after `drop_covered_submaps` took it out of the map, and every background loop search copied all of them, twice when it optimized
the graph. Now the odometry covariance and the place of a dropped submap are outside the record and shared by the copies, the covariance goes when the submap does, and the second copy is gone.
Measured with the backend alone: 3,600 submaps (two hours at 1 m/s) on a synthetic 62 m loop, 3,537 of which left the map, background search, one malloc arena, two runs each, all four at the same time:

| | before | after |
| --- | --- | --- |
| growth of the live heap from submap 600 on, per 1,800 submaps | 4.4 MiB | 2.7 MiB |
| growth of the RSS, likewise | 4.65, 4.65 MiB | 4.18, 3.98 MiB |
| mean RSS, last sixth | 96.5, 96.3 MiB | 96.4, 96.3 MiB |
| CPU time | 182, 181 s | 180, 183 s |

- The heap grows more slowly, but little of that reaches the RSS: 0.6 MiB per hour, and no difference in level after two hours. The 2.6 MiB per hour of the heap profile are not gone. With the search in line the
  trajectories and loop edges are byte-identical.
- What is left takes a larger change: the dropped submaps would have to leave the list itself, whose positions the loop search, the edges and the descriptors use as numbers. Not done.
- In the lifelong node: see the run below.

**Both changes in the real node: rule, written before the run (2026-12-27).** Four real nodes without Nav2 on one simulated sensor, 7,200 simulated seconds at twice real time, one malloc arena and the
options of "Two hours with the four settings": two with the code before both changes (722c4eeb: the live poses are in a file already), two with the code after them (64458f3a: RKO-LIO's poses in its file, the
smaller submap records). The recorded drives are lost, so this is a new one: laps of 152 m of the same world (`branches2`) at up to 1 m/s, steered on the simulator's truth, on a store with one first session.
RSS and heap are therefore compared within this run only, not with the tables above. In each node a thread also writes malloc's own count of the memory in use every 10 s, because equal nodes differed by up to
4 MiB per hour in RSS, more than the RSS effect expected here. Then each is finished in turn. The changes count as confirmed in the node if

1. the live heap of both nodes with them grows at least 3 MiB per hour slower than that of both without (straight-line fits from 20 minutes on; expected: 4.0 + 1.7 = 5.7),
2. the RSS grows more slowly on average (expected: 2.8 + 0.6 = 3.4 MiB per hour; reported with the spread, not a proof by itself),
3. the CPU time for the drive is at most 1.02 times the others' on average,
4. the peak while finishing is on average at most 5 MiB higher,
5. all four sessions finish without an error, no scan is dropped, `odometry_tum.txt` has the same number of lines in all four, and the rmse of the live pose against the truth is at most 0.02 m worse on average.

Rates are per simulated hour, as above.

**Result (2026-12-27): pass, 5 of 5.** 7,081 m, no collision. MiB unless stated:

| | before, A | before, B | after, A | after, B |
| --- | --- | --- | --- | --- |
| live heap growth from 20 minutes on, per hour | 10.4 | 10.0 | 5.2 | 6.3 |
| RSS growth, likewise | 13.9 | 16.6 | 9.4 | 9.8 |
| mean RSS, last eighth of the drive | 265.8 | 270.7 | 254.9 | 254.6 |
| highest RSS while driving | 322.6 | 327.9 | 309.4 | 314.5 |
| CPU time for the drive, s | 1,485 | 1,485 | 1,486 | 1,488 |
| peak while finishing | 325.3 | 344.2 | 329.6 | 331.3 |

1. Pass: the closest pair is 3.7 MiB per hour apart (at least 3 asked), the means 4.4 (5.7 expected).
2. Pass: 15.3 against 9.6 on average, 5.7 MiB per hour less. More than the 3.4 expected; equal nodes differ by up to 2.7, so the surplus is not a finding.
3. Pass: CPU time 1.001 times the others'.
4. Pass: 4.3 MiB lower on average, less than the 19 between the two equal nodes without the changes. So no difference shown.
5. Pass: all four sessions added, no error, 71,999 live poses and 72,000 lines of odometry each, live pose rmse 0.079 m in all four (0.161 m at most).

- A first run was cut off after 6,300 of 7,200 seconds when the container restarted. It is not used for the decision. Up to there its heap grew by 8.5 and 7.4 MiB per hour before
  and 3.2 and 5.6 after the changes, its RSS by 14.7 and 14.5 against 10.7 and 8.7.
- The nodes still grow by about 10 MiB per hour of RSS. At that rate 24 hours would add about 230 MiB; an extrapolation, not a measurement.
- Without Nav2, on a steered drive on an x86 PC. Not measured on a Jetson or a robot.

**What still grows after both changes (2026-12-27).** The same kind of drive through `Session` without ROS, 5,400 simulated seconds, one plain run, one with jemalloc's heap profile and one with Python's
tracemalloc, all at the same time. Growth from 20 to 90 minutes:

| live heap | MB per hour |
|---|---|
| RKO-LIO's local map | 3.4 |
| the backend: submap records and the like | 0.9 |
| mostly small Python objects | 0.8 |
| all | 5.1 |

- *The local map* covers the whole building after one lap, nothing in it is farther than `max_range`, so nothing is removed. New points still find room: the odometry's height wanders by up to 0.6 m over the two
  hours, so floor and walls are put into neighbouring voxels bit by bit. That is the likely cause, not a tested one. It slows down: 77,000 points were added between minutes 6 and 12, 8,000 in the
  last 6 minutes. Every voxel is full at 20 points; the 53,000 voxels at the end would then hold 1.07 million, against room for 0.86 million now.
- *Python:* 0.9 MiB per hour by tracemalloc, nearly all of it the table of contents of the zip file with the scans of each keyframe, one entry per submap.
- `local_map_compact_points: true` (RKO-LIO, off by default, already used by the global presets since G22) stores the map's points in half the space. One more run with it:

| | as now | compact |
|---|---|---|
| RSS after 20 minutes | 162.1 MiB | 144.9 MiB |
| RSS after 90 minutes | 170.8 MiB | 153.4 MiB |
| RSS growth in between, per hour | 7.9 MiB | 7.6 MiB |
| CPU time | 1,132 s | 1,084 s |

  The odometry is as accurate: 0.067 m rmse horizontally in both against the truth (recomputed from the drive's commands), 0.349 and 0.347 m in height. The two trajectories are not equal: up to 0.45 m
  apart, 0.04 m on average, where the rounding of the points grows into another height drift.
  So about 17 MiB less at any time; the growth is not measurably different. The two runs did not have the same load beside them, so the CPU times only say that it does not cost much. Not measured in the node.
- The real node had an RSS of about 255 MiB at the end of its two hours, `Session` alone 171 after 90 minutes. That comparison was wrong, see below.

**What the node holds beyond the memory in use (2026-12-27).** The 171 MiB were read right after the free memory had been given back to the system, the node's 255 are a mean. At the same moment of the same drive
(after about 10 minutes, neither just trimmed) the node had 236 MiB and `Session` without ROS 229:

| RSS, MiB | node | without ROS |
|---|---|---|
| heap | 118 | 135 |
| other anonymous memory | 30 | 24 |
| libraries and Python, partly shared with other processes | 86 | 69 |
| DDS shared memory | 1 | 0 |

- ROS and DDS add little: 17 MiB of library pages, some of which other processes share.
- Of the node's heap only about 73 MiB are in use (malloc's own count). The rest is freed memory that glibc keeps. The node gives it back every 30 s and every 10 submaps, but it is back within seconds:
  `Session` allocates about 250 MB per simulated second, 200 of them in blocks of 128 KiB and more, mostly for single scans and for the scans around each keyframe.
- glibc maps large blocks one by one and returns them at once, but raises the limit for "large" up to 32 MiB as soon as such a block is freed. From then on they come from the heap. A fixed limit stops that. Three runs
  of four nodes at a time, 1,080 simulated seconds, one arena; the last 10 minutes, and the CPU time of the whole drive against the plain node of the same run:

| `MALLOC_MMAP_THRESHOLD_` / `MALLOC_TRIM_THRESHOLD_` | mean RSS | peak while driving | peak while finishing | CPU time |
|---|---|---|---|---|
| not set (4 nodes) | 233 to 236 MiB | 274 to 283 | 303 to 311 | |
| 128 KiB / 128 KiB | 194 | 222 | 250 | +18 % |
| 128 KiB / 8 MiB | 197 | 226 | 252 | +15 % |
| 256 KiB / 4 MiB | 204 | 249 | 273 | +9 % |
| 512 KiB / 4 MiB | 219 | 271 | 299 | +4 % |
| 1 MiB / 1 MiB | 222 | 276 | 307 | +4 % |
| 128 KiB / 128 KiB and `local_map_compact_points` | 179 | 207 | 233 | +19 % |

  So up to 40 MiB of the mean and 50 of the peaks can be had, but for CPU time: every block is mapped and its pages are cleared again each time. One node each, development runs without a rule.
- *Tried and dropped:* the thinning of a keyframe's scans (`StoreRelocalizer.thin`) makes room for a normal, a covariance and two colours of each of 250,000 points, 64 MB it never uses. Without that the results are the same bit for bit,
  but the memory was never touched, so neither its CPU time nor its peak changed, and two nodes with the change had 8 MiB *more* RSS than two without (244 against 236).
- To save both, the large buffers would have to be used again instead of allocated for every scan. Not tried.

**Using the scans' arrays again: rule, written before the run (2026-12-27).** The windows of scans around each keyframe (`KeyframeWindows`) now reuse their arrays and take one scan after the other, the odometry's scan goes
to numpy without a copy, and the backend's message without one of two. The windows are the same bit for bit (900 synthetic scans). In one development run of 1,080 simulated seconds the node had 223 instead of 233 MiB RSS on
average over the last 10 minutes, a peak of 237 instead of 273 while driving and 276 instead of 301 while finishing, for 3 % less CPU time, with a byte-identical `odometry_tum.txt`.
Now four nodes on the same kind of drive, two with the change (A, B) and two without. It is confirmed if

1. the mean RSS of the last 10 minutes is lower on average, and that of both nodes with it below both without,
2. the peak while driving is at least 15 MiB lower on average, and that while finishing not higher,
3. the CPU time for the drive is not higher on average,
4. `odometry_tum.txt` is byte-identical in all four and all sessions finish without an error.

**Result (2026-12-27): pass, 4 of 4.** 1,054 m, one arena. MiB unless stated:

| | with, A | with, B | without, A | without, B |
| --- | --- | --- | --- | --- |
| mean RSS, last 10 minutes | 220 | 223 | 235 | 235 |
| peak while driving | 235 | 238 | 277 | 279 |
| peak while finishing | 278 | 280 | 314 | 311 |
| CPU time for the drive, s | 207.4 | 207.1 | 213.0 | 213.1 |

- 13 MiB less on average, 41 less at the peak while driving, 33 less while finishing, for 2.7 % less CPU time. The odometry is byte-identical in all four and every session was added.
- The heap in use is about 7 MiB higher, the arrays that are kept. What glibc holds on top of it shrinks more.
- With `MALLOC_MMAP_THRESHOLD_` at 128 KiB and `MALLOC_TRIM_THRESHOLD_` at 8 MiB as well (development run): mean 201, peaks 214 and 253, for 7 % more CPU time than the old code without it; 15 % before.
- RKO-LIO's preprocessing makes room for a hash table of 1 MB for every scan. That is in its own repository and not changed.
- 18 simulated minutes on an x86 PC, without Nav2. Not measured on a Jetson or a robot, nor over two hours.

**The compact local map in the node: rule, written before the run (2026-12-27).** `local_map_compact_points: true` in the odometry's parameter file, on top of the change above. Two runs of four lifelong nodes at a
time on one simulated drive of 1,080 simulated seconds, two with it and two without, one arena: once the laps from before, once a route that also turns into the side corridors, which was not driven with it before. It
goes into the node's README as a recommended setting if in both runs

1. the mean RSS of the last 10 minutes is at least 10 MiB lower on average, and that of both nodes with it below both without,
2. neither the peak while driving nor that while finishing is higher on average,
3. the CPU time for the drive is not more than 1 % higher on average,
4. the horizontal rmse of the poses against the truth is not more than 0.02 m worse on average,
5. all nodes finish and add their session.

It stays off unless set, in every case.

**Result (2026-12-27): pass, 5 of 5 in both runs, the CPU time narrowly.** Averages of two nodes each, MiB unless stated:

| | laps, as now | laps, compact | side corridors, as now | side corridors, compact |
| --- | --- | --- | --- | --- |
| mean RSS, last 10 minutes | 221 | 206 | 240 | 220 |
| peak while driving | 238 | 218 | 257 | 233 |
| peak while finishing | 281 | 259 | 314 | 290 |
| CPU time for the drive, s | 208.2 | 208.7 (+0.2 %) | 245.2 | 247.2 (+0.8 %) |
| horizontal rmse, m | 0.078 | 0.077 | 0.053 | 0.053 |

- 15 and 19 MiB less on average, 20 and 24 at the peak while driving, 22 to 24 while finishing. Every compact node is below every other one.
- These are the second try. The first two runs were cut while the nodes finished, by a time limit in the measuring script, so they do not count. Their drives were complete, with 16 and 18 MiB less and +1.1 % and +0.5 % CPU time:
  the first alone would have missed the 1 % of criterion 3. In all four the CPU time is slightly higher, by 0.6 % on average, unlike the run without ROS, whose load was not the same.
- The poses are not the same bit for bit, only as accurate.
- Simulation on an x86 PC, without Nav2. Not measured on a Jetson or a robot.
- Now in the node's README; off unless set.

**Two hours with Nav2 and both savings: rule, written before the run (2026-12-27).** `branches2`, a stored map with one session, laps of five goals for 7,200 simulated seconds at twice real time with Nav2 in one process
(`nav2_composed`, `bt_loop_ms:=100`), the options of "Two hours with the four settings" and one malloc arena. The exact command and store of the earlier runs are gone with their container: the goals are the four corners
and the middle of one side of the same loop, the store is another first session, and Nav2 was installed again. Node 0 has the reused arrays and `local_map_compact_points` and serves Nav2. Two more nodes listen to
the same sensors: node 1 like node 0, node 2 with the code before the reused arrays and without the compact map. When the drive is over they finish one after another. It passes if

1. every goal is reached without a collision, nothing ends early, all three sessions are finished without an error,
2. node 0's pose is within 0.5 m of the truth at its own stamp, its rmse at most 0.12 m, and the newest pose in TF never more than 0.5 simulated seconds old,
3. node 1 is at least 20 MiB below node 2 in the mean RSS of the last eighth of the drive and at least 30 MiB at the peak while driving, and not above it at the peak while finishing,
4. node 1 takes no more CPU time for the drive than node 2,
5. node 0 stays below its earlier peak of 343 MiB, finishing included, node and Nav2 together below 436 MiB (PSS), and the mean RSS of node 0 in the last ten simulated minutes is at most 30 MiB above that at half time.

**Result (2026-12-27): pass, 5 of 5, but nodes 1 and 2 were in the wrong place of the stored map.** 6,682 m in 7,269 simulated seconds, one run. MiB unless stated:

| | node 0, with Nav2 | node 1, both savings | node 2, code before, not compact |
| --- | --- | --- | --- |
| mean RSS, last eighth | 230 | 232 | 266 |
| peak while driving | 245 | 245 | 323 |
| peak while finishing | 290 | 293 | 342 |
| mean RSS around half time -> last ten minutes | 222 -> 232 | 223 -> 232 | 259 -> 267 |
| CPU time for the drive, s | 1,418 | 1,382 | 1,414 |

1. 220 of 220 goals, no collision, all three sessions finished without an error. Nav2's container crashed at exit after the run had ended (known, in the installed packages).
2. Node 0 at its own stamp: 0.08 m at most, 0.033 m rmse. The newest pose in TF was at most 0.22 simulated seconds old.
3. Node 1 against node 2: 34 MiB less on average, 78 at the peak while driving, 49 while finishing. 4. 2.3 % less CPU time.
5. Node 0: 290 MiB at most (343 allowed), node and Nav2 together 356 (PSS, 436 allowed), +11 MiB from half time to the end (30 allowed). Nav2 alone: 167 at most, 0.05 s of CPU per simulated second against 0.20 of the node.

- *The wrong place.* The measuring script went on sending nodes 1 and 2 the pose of the start until they were located, but they were ready only after the robot had left. At 29.6 s they accepted it, 14 m and 90 degrees off, where another
  stretch of corridor looks alike. Their trajectories have the right shape (0.03 m rmse once moved back), but lie elsewhere in the stored map, so `drop_stored` and `detect_changes` compared with the wrong part of it and their stores
  have 55 MB afterwards, that of node 0 has 41. Both did the same work, so the comparison between them stands, though not for a node in the right place. Node 0 was in the right place and is 36 MiB below node 2 while it also serves Nav2.
- *Open:* a pose this far off is outside what the README allows (2 m, 20 degrees), but the node took it, reported `localized` and added the session to the store in the wrong place. Not looked into yet.
- The goals, the store and the installed Nav2 are not those of the earlier runs, so the drop from their 339 to 343 MiB is not only the two savings.
- Simulation on an x86 PC at twice real time. Not measured on a Jetson or a robot.

**A wrong initial pose (2026-12-27).** A pose on `/initialpose` is accepted as soon as one keyframe of the running session fits the stored keyframes near it: at least 60 % of its points within 0.3 m of one of them, less than 2 m and 20
degrees from the pose, and a second stored keyframe agrees. Nothing asks whether another place fits better. Replayed on `branches2`: the stored map of the two-hour run (238 keyframes) and, as
queries, its 68 new keyframes, for which the true place is known, and the stored ones. Wrong poses are those of other stored keyframes, at least 4 m or 40 degrees off.

| | accepted | share of points that fit, median (range) |
|---|---|---|
| right pose, up to 1.5 m and 15 degrees off | 204 of 204, all in the right place | 0.98 (0.92 to 0.99) |
| wrong pose | **380 of 1,258**, all wrong (one only in its heading, by 180 degrees) | 0.73 (up to 0.95) |

The case of the run is among them: a keyframe at (29.2, 2.6) was accepted at (15.6, -0.2) with 0.66, while its true place fits with 0.96.

*A check that would have refused it.* Before a pose is accepted, the eight stored keyframes that look most alike (Scan Context, as in `relocalize_anywhere`) are registered too. If one of them, more than 1 m or 10 degrees away, fits by
more than 0.03 better, the pose is refused, and tried again at the next keyframe as today. A prototype in Python, the margin chosen on the first row:

| | right poses refused | wrong poses refused, of those accepted before |
|---|---|---|
| all of the above | 0 of 204 | 379 of 380 |
| part of them, 20 % of the bearings hidden by boxes 2 to 5 m away | 1 of 68 | 52 of 52 |
| 40 % hidden | 0 of 68 | 55 of 56 |
| 60 % hidden | 1 of 68 | 55 of 56 |
| the true place is not in the stored map | - | 60 of 93 |

- A higher share alone would not do: with 60 % hidden a right pose fits with 0.80, a wrong one with up to 0.95 when nothing is hidden. The comparison does not depend on how much has changed.
- It costs about 0.3 s once a place has been found (0.6 at most) and 0.15 s to describe the 238 stored keyframes, on an x86 PC.
- It cannot tell when the true place is not in the map: then a third of the wrong places found would still be accepted.
- One simulated building with corridors that look alike, which makes wrong places easy to accept. Not tested on recordings of a real site. Not implemented yet.

**The check implemented: rule, written before the confirming runs (2026-12-27).** It is in the core now (`StoreRelocalizer.better_elsewhere`, in C++) and always on for a given initial pose; `first_submap` and `anywhere` are as before. On the
keyframes above it refuses 380 of the 380 wrong poses and none of the 204 right ones, in 0.25 s (0.47 at most). `long_loop2`, driven once to test the script: 6 of 280 right ones and 231 of 252 wrong ones.
To confirm it, buildings this check has not seen: `grid`, `mine_branches` and `ladder_tunnels`, with the calibration route stored once and driven a second time the other way round, 0.3 m off the centre line and with other sensor noise.
Up to 150 keyframes of the second drive, each with 2 right poses (up to 1 m and 12 degrees off) and 6 wrong ones (other stored keyframes, also turned round, at least 4 m or 40 degrees off). Judged are the poses
that would be accepted without the check, right meaning within 1.5 m and 10 degrees of the truth. It passes if

1. of the right ones at most 3 % are refused over all three buildings, and at most 5 % in each,
2. of the wrong ones at least 80 % are refused over all three, and at least two thirds in each,
3. a real node on the stored map of `branches2`, first given the pose of another corridor and then the right one, refuses the first and is located within 0.3 m by the second.

`ring`, whose halves are the same but for the boxes, is reported but not judged.

**Result (2026-12-27): pass, 3 of 3.** Accepted without the check, and how many of these it refuses:

| | right poses: refused | wrong poses tried | accepted without the check | refused now | still accepted |
|---|---|---|---|---|---|
| `grid` | 4 of 288 (1.4 %) | 864 | 372 | 324 (87 %) | 48 |
| `mine_branches` | 0 of 298 | 900 | 364 | 320 (88 %) | 44 |
| `ladder_tunnels` | 2 of 298 (0.7 %) | 900 | 402 | 295 (73 %) | 107 |
| together | 6 of 884 (0.7 %) | 2,664 | 1,138 (43 %) | 939 (83 %) | 199 (7 % of those tried) |
| `ring`, not judged | 0 of 276 | 828 | 235 | 232 | 3 |

- The real node, standing in one corridor and given the pose of another three times: the code before accepted it and drove on with 24.8 m rmse. Now it refused all three, took the right pose at once and was 0.06 m off at most.
- It is weakest in bare tunnels: there some wrong places fit as well as the right one, and no comparison of single scans can tell them apart.
- The place named in the log is one that fits better, in these three buildings the true one in only 146 of 939 cases (in `branches2` 345 of 380). The message says so.
- A refused right pose is not lost: it is tried again at the next keyframe, or when it is sent again.
- Simulation only. Not tested on recordings of a real site or on a robot.

**On real recordings: rule, written before the runs (2026-12-27).** NCLT (University of Michigan, one campus outdoors, Velodyne HDL-32E on a Segway), the 150 m square and the windows of the map-update evaluation
(`bench_report/data/long_term_2026-11/nclt/windows.json`). Days that evaluation had already used, so nothing kept back is spent, and none was looked at for this check. Stored: 2012-01-15 and 2012-02-18, one session each.
Queries: 2012-05-26 (first, also to test the script) and 2012-06-15 against the first, 2012-11-16 and 2012-11-04 against the second, so four to nine months later. The code and its margin of 0.03 stay as merged.
The true pose of a keyframe comes from NCLT's ground truth, refined by ICP of the two whole maps as in `registration_diagnosis.py`; right means within 1.5 m and 10 degrees of it.
Right poses are tried for up to 150 keyframes that lie within 3 m of a stored one, 2 each, up to 1 m and 12 degrees off; wrong ones as before, 6 each, at least 4 m or 40 degrees off. It passes if

1. of the right poses accepted without the check at most 3 % are refused over the four days, and at most 5 % on each,
2. of the wrong ones accepted without it at least two thirds are refused over the four days, if there are at least 30; with fewer the number is only reported.

Also reported: how many right poses are accepted at all, wrong poses for keyframes farther than 5 m from every stored one, and the time.

**Rule amended after the first day, before the other three (2026-12-27).** 2012-05-26 on 2012-01-15, code as merged: 285 of 300 right poses accepted and none of them refused; none of 1,200 wrong poses accepted even without the check.
But the check took 2.4 to 15 s per pose (alone, x86 PC, five keyframes; 0.25 s in simulation), because these scans have 14,000 to 56,000 points and up to eight places are registered. While it runs, scans wait or are dropped.
So the code changes now: the comparison uses at most 3,000 points of the scan (normals from all of them), registers only one of several keyframes at a place and none at the given pose itself. The margin stays 0.03.
The same five keyframes take 0.8 to 1.8 s, and every count of the simulated buildings above, `branches2` and `long_loop2` included, is the same as before. The other three days are run with this code only, and the first one again. The criteria stay.

**Result on real recordings (2026-12-27): criterion 1 passes; criterion 2 is not judged, too few cases.** Code as amended:

| stored | query | right poses tried | accepted without the check | of these refused now | wrong poses tried | accepted without the check | of these refused now |
|---|---|---|---|---|---|---|---|
| 2012-01-15 | 2012-05-26 | 300 | 285 | 0 | 1,200 | 0 | - |
| 2012-01-15 | 2012-06-15 | 300 | 252 | 0 | 1,200 | 3 | 2 |
| 2012-02-18 | 2012-11-16 | 300 | 259 (and 14, see below) | 0 | 1,200 | 0 | - |
| 2012-02-18 | 2012-11-04 | 300 | 293 | 0 | 1,200 | 0 | - |
| together | | 1,200 | 1,089 | 0 | 4,800 | 3 | 2 |

- Outdoors on this campus the check costs no right pose, four to nine months after the map was made. It also has next to nothing to do there: a wrong pose is hardly ever accepted, because the places do not look alike.
  Whether it catches the wrong corridor in a real building is still open; only the simulated buildings speak for it.
- 1,200 of the wrong poses (50 keyframes per day) belong to keyframes farther than 5 m from every stored one. None of them was accepted.
- 97 of the 1,200 right poses (8 %) were not accepted by the registration itself, as before this check.
- 14 right poses of 2012-11-16 were accepted 1.6 to 2.1 m from the reference. Along that street the offset shrinks evenly from 2.1 m to 0.1 m, and starting from the reference itself gives the same pose where it is
  accepted. That points to the reference (one rigid placement of a whole map) and not to a wrong place. The check refused none of the 14.
- Time of registration and check together, four processes at once on the x86 PC: median 1.3 to 1.8 s, at most 5.5 s; the first day took 7.0 s (at most 37 s) with the code before the change. The node's queue holds 50 scans, 5 s at 10 Hz:
  before, scans would have been dropped while a pose was checked. On a slower computer that can still happen, so give the pose while the robot stands. Not measured on a Jetson or a robot.

**In a real building: rule, written before any pose was tried (2026-12-28).** [SLABIM](https://huggingface.co/datasets/BobH62/SLABIM) (HKUST main building, handheld Livox MID-360; Huang et al., ICRA 2025, arXiv 2502.16856; no licence is stated, so
nothing of it is copied here): nine recordings on floors 3 to 5, three per floor, whose corridors have nearly the same plan on every floor. Each was mapped alone with the walking preset and put into the frame of the building model with
the transform the dataset gives; the floors are 10 m apart in height. `4F_Region1` is left out: my map of it is visibly bent. Recordings of one floor overlap only where two regions meet.

- Map: the keyframes of all the other seven recordings together, all three floors. The query's own recording is never in it.
- Queries: keyframes within 3 m of a keyframe of another recording of the same floor. The true pose is the building-model placement refined by ICP against the three nearest of those; only queries with at least 75 % of their points within 0.3 m
  after it count (about 58 of 70). Right means within 1.5 m and 10 degrees.
- Right poses: 4 per query, up to 1 m and 12 degrees off. Wrong ones: the same spot on the other two floors where the map has a keyframe within 3 m, and 20 random stored keyframes, half of them turned round, at least 4 m or 40 degrees off.
- Code and margin as merged (#881). It passes if at most 5 % of the right poses accepted without the check are refused, and at least two thirds of the wrong ones accepted without it are (if there are at least 30, else only reported).
- Reported, not judged: the wrong poses on another floor alone; and keyframes more than 5 m from every other recording of their floor, whose true place the map does not hold, with the pose of the same spot on another floor. There the check has
  nothing better to find. Also the time.

It is few places: about 60 keyframes in three stretches of corridor.

**Result in a real building (2026-12-28): fail, both criteria, narrowly.** 52 keyframes had a usable true pose. (A first start stopped before any pose was tried: the published transforms are rounded and had to be made exact rotations.)

| | tried | accepted without the check | refused now |
|---|---|---|---|
| right poses | 208 | 149 | 8 (5.4 %; at most 5 % allowed) |
| wrong, same spot on another floor | 88 | 37 (42 %) | 15 (41 %) |
| wrong, another stored place | 1,040 | 24 (2 %) | 21 (88 %) |
| wrong together | 1,128 | 61 | 36 (59 %; at least 67 % asked) |
| not judged: true place not in the map, same spot on another floor | 662 | 223 (34 %) | 68 (30 %) |

- The check helps in a real building, but less than in simulation (83 %). It is good against other stored places and weak against the same corridor on another floor:
  there 22 of the 37 accepted wrong poses still pass, a quarter of the 88 tried.
- A robot on a floor the map does not hold is located on another floor in a third of the tries, and the check refuses less than a third of those. With floors that look alike, the operator has to get the floor right.
- The 8 refused right poses are two keyframes with 4 poses each. At both, another floor fits the scan better than the true place (0.99 against 0.96, and 0.87 against 0.82 of the points). Refused poses are tried again at the next keyframe.
- Of the 25 wrong poses that still pass, 13 have a true place that registers and fits better by more than the margin of 0.03. It was not among the eight stored keyframes that are compared.
- Tried afterwards on the same data, so not a confirmation: with 20 instead of 8, 42 of 61 wrong poses are refused (69 %), but also 13 of 149 right ones (8.7 %), and it takes twice as long. The code stays at 8.
- Registration and check together, four processes at once: median 0.5 s, at most 1.4 s.
- Three stretches of corridor in one building, recorded within four weeks, handheld. No robot.

**Prototype: decide over several keyframes when it is close (2026-12-28, exploratory).** Python only, nothing in the code. The place given and every look-alike found so far are kept as candidates for the whole session, and each is scored at
every keyframe (about 2 m apart) by the share of points that fit. The given place is accepted as soon as it leads every other by 0.05 on average, refused as soon as it is behind by 0.05, and otherwise the next keyframe decides, up to five;
if none of them refuses it, it is accepted. Cases are poses that registration accepts:

| | today (one keyframe, margin 0.03) | several keyframes, only when close | always five keyframes, margin 0.03 |
|---|---|---|---|
| SLABIM, wrong refused | 36 of 61 (59 %) | 49 (80 %) | 56 (92 %) |
| SLABIM, right refused | 8 of 149 (5.4 %) | 4 (2.7 %) | 23 (15 %) |
| simulated buildings, wrong refused | 358 of 420 (85 %) | 371 (88 %) | 392 (93 %) |
| simulated buildings, right refused | 1 of 180 | 0 | 1 |
| SLABIM, true place not in the map, refused | 67 of 223 (30 %) | 92 (41 %) | 139 (62 %) |
| right poses decided at once, SLABIM / simulated | all | 78 % / 29 % | almost none |

- It gains most where today's check is weakest, and refuses fewer right poses. The price: when it is close, the robot is located only after it has been moved 2 to 8 m by hand. In the simulated corridors, which all look alike, that is the rule.
- The two margins and the limit of five were picked from twelve settings on these same data. It has to be confirmed on a building not used here before it goes in.
- Most wrong poses on SLABIM come from few places (22 starts for the other floors), and the overlaps are short: five keyframes often leave them. In simulation the truth served as odometry between keyframes.

**The prototype in other buildings: rule, written before any pose was tried (2026-12-28).** [Hilti SLAM Challenge 2023](https://huggingface.co/datasets/Hilti-Research/hilti-slam-challenge-2023) (CC BY-NC-SA 3.0; Nair et al., 2024), handheld,
Hesai PandarXT-32, buildings under construction. Site 1: floors 1 to 3, one recording each, and a fifth recording that passes all three, cut into two stretches after its stairs, where my odometry failed. Site 3: one floor, four recordings.
Recording 4 of site 1 is left out (my map of it is wrong). Mapped with the Hilti 2022 parameters plus the walking preset's localizability settings, chosen by the control points alone, without loop closing; placed by the control points.

- As on SLABIM: the map holds the other recordings of the site, never the query's own; the true pose is refined by ICP against the three nearest keyframes, and at least 75 % of the points must fit (123 keyframes: 93 on site 1, 30 on site 3).
  4 right poses per keyframe; wrong ones at the same spot on the other floors of site 1 and 20 random ones. Judged are the poses registration accepts.
- The prototype is frozen: accept at a lead of 0.05, refuse at 0.05 behind, up to five keyframes, eight look-alikes per keyframe. It is compared with today's check (one keyframe, 0.03) on the same poses.
- It passes if, over both sites, (1) at most 5 % of the right poses are refused, and (2) at least two thirds of the wrong ones are, and more than today's check refuses. With fewer than 30 wrong poses accepted by registration, (2) is not judged.
- Reported: each site alone, wrong floors alone, and how many keyframes a right pose needs.
- *Added after a first, invalid run.* The prototype script found no look-alike for 352 of 355 accepted poses, so it never refused. The scanner of this data is mounted upside down, and the script started its registrations from the stored body pose,
  upside down too, where the product starts from the level one. Only that line of the script is corrected; policy, poses and criteria stay. That run also showed that registration accepts only 9 of the 2,620 wrong poses, so (2) will not be judged.

**Result in other buildings (2026-12-28): not confirmed; (1) passes, (2) cannot be judged.** With the corrected line; cases are poses that registration accepts:

| | today's check | prototype |
|---|---|---|
| right refused, both sites | 0 of 342 | 2 (0.6 %, limit 5 %) |
| wrong refused, both sites | 8 of 9 | 8 of 9 |
| of these, site 1, same spot on another floor | 2 of 3 | 2 of 3 |
| of these, site 3, random places | 6 of 6 | 6 of 6 |

- Registration alone turns away 2,611 of the 2,620 wrong poses: these unfinished floors differ from each other. The 9 left are far below the 30 the rule asks for, and on them the prototype does no better than today's check.
- 340 of the 342 right poses are accepted at the first keyframe, so the wait costs next to nothing here. The two refused ones are one place, refused at the third keyframe. Of 492 right poses tried, 146 get no registration, and 4, at one keyframe, end elsewhere; both checks accept those.
- The wrong floor both let through fits 90 % of the points, and the prototype found no other place to compare it with.
- The SLABIM scanner is tilted by 27 degrees, so the same fault touched the exploratory table above. Run again with the correction: wrong refused 48 of 61 (was 49), right refused 4 of 149 (same), place not in the map 93 of 223 (was 92). The simulated
  scanner is level within 5 degrees; not run again.
- So the gain seen on SLABIM (59 % to 79 % of the wrong ones) still rests on the data it was tuned on. Confirming it takes a finished building whose floors look alike.

**Looking for floors that look alike (2026-12-28).** Two candidates, neither evaluated yet:

- *Hilti 2023, site 2*, a three-storey underground car park under renovation, mostly recorded by a tracked robot (RoboSense BPearl). The floors do share their shape. Under the 2.5 m ceiling most points lie on the floor and the ceiling, and odometry slid until
  its voxels were raised from 0.25 to 1 m and nine tenths of those points dropped; then five stretches on three floors fit the surveyed distances within 0.6 m (one passes a single point and cannot be checked).
  But no floor is driven twice at one place, so right poses cannot be tested, and no pose was tried.
- *[NUFR-M3F](https://github.com/neufieldrobotics/NUFR-M3F), ISEC building* (Kaveti et al., 2023): one robot with an Ouster OS-128 on five floors of an office building; its authors call the first loops on floors 5, 4 and 2 nearly identical. The host limits
  downloads: about ten of the 45 files needed are here, floor 5 except its end, and 17 s of floor 4. Mapping works: after some 90 m the robot is back at its start within about 0.6 m, without loop closing, with the same trajectory from three settings.

**NUFR-M3F: rule, written before any pose was tried and before most of the data was read.**

- Scans thinned to every second point, the scanner's own IMU, the parameters of the Hilti run (site 1), no loop closing. Floor 5 (first loop; the rest; the return at the end), floor 4, and floor 2 (first loop, second loop) are separate recordings, with floor 3 if it can be read.
- Recordings of one floor are joined by registering them to each other, floors are laid over each other by their common layout, 5 m apart. A true pose counts if ICP against another recording of the same floor fits at least 75 % of the points.
- The poses tried, the frozen prototype, and the criteria are those of the Hilti rule: at most 5 % of the right poses refused; at least two thirds of the wrong ones refused, and more than today's check refuses; with fewer than 30 wrong poses accepted
  by registration that part is not judged. If the host does not give the data for floor 5 and one more floor, there is no result.

**Result on NUFR-M3F (2026-12-29): fail; the prototype is no better than today's check, and does not go in.** Floors 5, 4 and 2 were read (24 files; the host's limit came again before the return to floor 5 and floor 3). Cases are poses that registration accepts:

| | today's check | prototype | asked |
|---|---|---|---|
| right refused | 0 of 260 | 0 of 260 | at most 5 %: pass |
| wrong refused | 66 of 71 (93 %) | 66 of 71 (93 %) | two thirds: pass; more than today's: **fail** |
| of these, same spot on another floor | 59 of 63 | 59 of 63 | |
| of these, random places | 7 of 8 | 7 of 8 | |
| floor 4, which is not in the map (reported only) | 21 of 80 (26 %) | 16 of 80 (20 %) | |

- The floors are as alike as hoped: half of the poses on a wrong floor (63 of 128) pass registration. Yet one keyframe tells them apart whenever the right floor is in the map: both checks decide all 331 of these cases at the first keyframe.
- Of the five wrong poses kept, four belong to places where the other floor would lead from the second keyframe on; the prototype had already accepted. Tuning for that would be tuning on this data.
- When the floor is not in the map, three of four wrong poses pass today's check, and waiting (3.2 keyframes on average) refuses fewer still. Comparing with other places cannot answer this; it needs a test of the fit itself, or the floor from elsewhere.
- Flat floors came out flat (the scanner stays 1.47 to 1.58 m above the fitted floor in all six stretches). The true poses moved at most 0.17 m in the final ICP. 67 keyframes have one; all were recorded by the same robot within half an hour.
- SLABIM remains the only data where several keyframes helped, and it is the data they were tuned on. Today's check stays as it is.

**Is the robot on a floor that is not in the map? The scan alone does not say (2026-12-29, exploratory, nothing in the code).** Poses that registration accepts, compared with the three nearest stored keyframes:
65 right and 231 on another floor at the same spot (NUFR-M3F), 149 right, 37 on another floor and 223 absent ones (SLABIM), and 293 right ones on NCLT outdoors, 4 to 9 months after the map was made.

| refused if | NUFR-M3F other floor | SLABIM other floor / not in the map | right: NUFR-M3F / SLABIM / NCLT |
|---|---|---|---|
| under 75 % of the points within 0.3 m | 14 % | 5 % / 6 % | 0 / 0 / 1 % |
| under 85 % within 0.3 m | 59 % | 24 % / 27 % | 6 / 1 / 31 % |
| under 50 % within 0.1 m | 19 % | 0 % / 3 % | 0 / 0 / 40 % |
| under 65 % within 0.1 m | 76 % | 14 % / 18 % | 8 / 0 / 57 % |

- The share within 0.1 m separates best on one day (AUC 0.92 on NUFR-M3F, 0.80 and 0.86 on SLABIM), but after months a right pose often fits worse than another floor does on the same day. No threshold serves both.
- Points of the map the scan sees through, and the reverse, say little (AUC 0.53 to 0.65): the walls of these floors stand in the same places.
- The mean over 3 to 8 keyframes helps little (NUFR-M3F 0.91 to 0.93). All eight measures together, fitted on one building, refuse 49 to 70 % in the other at 5 % loss there, and then 53 to 76 % of the right poses on NCLT.
- NCLT is outdoors; no indoor data with months between runs was tried. Reading a floor needs something else: the person, a lift, a sign. The README now advises one store per floor and names the command that takes a wrong run off again.

**`save_memory`: rule, written before the run (2026-12-29).** A parameter of the node, off by default, sets glibc's two limits itself when it starts: `M_MMAP_THRESHOLD` 128 KiB, `M_TRIM_THRESHOLD` 8 MiB, the pair of the
development run after the arrays were reused. Two runs of four real nodes on one simulated drive of 1,080 simulated seconds at twice real time (`branches2`, no Nav2, one arena), two with it and two without:
once the laps, once the route into the side corridors with `local_map_compact_points: true` in all four. The node's README recommends it for computers short of memory if in both runs

1. the mean RSS of the last 10 minutes is at least 15 MiB lower on average, and that of both nodes with it below both without,
2. the peaks while driving and while finishing are both lower on average,
3. the CPU time for the drive is at most 12 % higher on average,
4. `odometry_tum.txt` is byte-identical in all four,
5. all four finish and add their session.

It stays off by default in every case.

**Result (2026-12-29): pass, 5 of 5 in both runs.** Averages of two nodes each, MiB unless stated:

| | laps, off | laps, on | side corridors (compact map), off | on |
| --- | --- | --- | --- | --- |
| mean RSS, last 10 minutes | 222 | 202 | 220 | 196 |
| peak while driving | 237 | 216 | 234 | 210 |
| peak while finishing | 283 | 257 | 290 | 264 |
| CPU time for the drive, s | 198.5 | 219.8 (+10.7 %) | 223.1 | 241.4 (+8.2 %) |

- 20 and 24 MiB less on average, 21 to 26 at the peaks. Every node with it is below every node without it. That is less than the 40 MiB measured before the arrays were reused, as in the development run.
- The odometry is byte-identical in all four nodes of each run, no scan was dropped, no collision (1,054 and 1,001 m).
- In CPU time it is 0.02 s more per second of driving.
- 18 simulated minutes on a first run (no stored map), on an x86 PC without Nav2. Not measured over two hours, on a Jetson or on a robot.

**Two hours with Nav2 and every memory setting: rule, written before the run (2026-12-29).** The drive, store, goals and settings of "Two hours with Nav2 and both savings", with the code of today (b1a28b07). All three nodes have
`local_map_compact_points` and one malloc arena; node 0 (serves Nav2) and node 1 have `save_memory: true` as well, node 2 has not. The script now gives nodes 1 and 2 the pose node 0 has at that moment, so that they start in the
right place of the stored map. A trial of 295 simulated seconds passed. It passes if

1. every goal is reached without a collision, no scan is dropped, all three sessions finish without an error and are added,
2. the poses each of the three nodes stores are within 0.5 m of the truth, their rmse at most 0.12 m, and after the first 10 seconds the newest pose in TF is never more than 0.5 simulated seconds old,
3. node 1 is at least 15 MiB below node 2 in the mean RSS of the last eighth of the drive, and lower at the peaks while driving and while finishing,
4. node 1 takes at most 12 % more CPU time for the drive than node 2,
5. node 0 stays below its earlier peak of 290 MiB, finishing included, node and Nav2 together below 356 MiB (PSS), and the mean RSS of node 0 in the last ten simulated minutes is at most 20 MiB above that at half time.

**Result (2026-12-29): pass, 5 of 5.** 6,687 m in 7,286 simulated seconds, one run. MiB unless stated:

| | node 0, with Nav2 | node 1, `save_memory` | node 2, without |
| --- | --- | --- | --- |
| mean RSS, last eighth | 204 | 204 | 231 |
| peak while driving | 219 | 220 | 245 |
| peak while finishing | 268 | 268 | 300 |
| mean RSS around half time -> last ten minutes | 200 -> 204 | 198 -> 205 | 227 -> 231 |
| CPU time for the drive, s | 1,782 | 1,710 | 1,593 |
| stored poses against the truth, rmse / max, m | 0.034 / 0.08 | 0.059 / 0.14 | 0.045 / 0.11 |

1. 220 of 220 goals, no collision, no scan dropped, all three sessions added without an error. Nav2's container crashed at exit again after the run had ended (known).
2. All three nodes were in the right place, from 9 s on. After the first 10 s the newest pose in TF was at most 0.30 simulated seconds old (0.22 in the run of 2026-12-27).
3. Node 1 against node 2: 27 MiB less on average, 25 at the peak while driving, 32 while finishing. 4. 7.4 % more CPU time.
5. Node 0: 268 MiB at most (290 before), node and Nav2 together 298 (PSS, 356 before), +4 MiB from half time to the end. Nav2 alone: 173 at most (RSS). From 20 minutes on
   the RSS of nodes 0, 1 and 2 grew by 5, 6 and 9 MiB per hour (straight lines).

- Three times in the two hours the pose came too late for Nav2's collision monitor: it stopped the robot and let it go on within 0.1 to 0.2 s where the log shows it. That did not happen on 2026-12-27. Whether the load of the computer or
  `save_memory` is behind it, this run cannot say, because only node 0 serves Nav2. See "Why Nav2's collision monitor stopped" below.
- The poses of the nodes differ a little because each located itself in the stored map at its own moment. One run does not say that either setting is more accurate.
- All CPU times are higher than in the run of 2026-12-27, Nav2's too (0.073 instead of 0.052 s per simulated second), so they compare only within this run. PSS shares the libraries among the three nodes; a node alone has more.
- Simulation on an x86 PC at twice real time. Not measured on a Jetson or a robot.

**Why Nav2's collision monitor stopped the robot three times (2026-12-29).** Mostly the simulation, not `save_memory`. Exploratory, no rule. Four nodes on one drive without Nav2, two with `save_memory` and two without; for each scan the wall
time from its arrival to that of its odometry, after the first 60 s:

| | median, ms | 99 %, ms | over 50 ms |
|---|---|---|---|
| twice real time, `save_memory` off / on | 18 / 20 | 86 / 89 | 20 / 22 % |
| real time, off / on | 15 / 17 | 123 / 124 | 27 / 27 % |
| twice real time, simulator corrected, off / on | 12 / 14 | 37 / 40 | 0.06 / 0.3 % |

- At real time the late scans were late by one whole scan period, in all four nodes the same ones. The odometry registers a scan once an IMU sample newer than its last point has come. The simulator sends the IMU samples of 0.1 s
  at once, and in a quarter of its scans the last points came up to 0.3 ms after the last sample. These scans waited for the next 0.1 s: 725 of the 730 late ones, and the other five were at the check of the initial pose. A robot's IMU
  with 200 samples a second sends the next one within 5 ms.
- The pose normally is up to 0.2 simulated seconds old and the monitor waits for 0.3. In each of the three stops it was missed by less than 1 ms of the scan's stamp, so a late scan and some work of the node at twice real time are enough.
- *Corrected:* `sim_bridge.py` puts points after the last IMU sample into the next scan, as a driver that cuts the stream by time does. With Nav2 (720 m, 25 of 25 goals) the oldest pose of each 10 s was then 0.12 instead of 0.20 s old on average
  and 0.20 instead of 0.30 at most, compared with the same stretch of the two-hour run, and the monitor did not stop the robot. That was 13 minutes; three stops in two hours would not have to show up in it.
- `save_memory` adds 1 to 2 ms to the median and about 3 ms to the 99 %.
- *Found on the way, not the cause here (the last row of the table has this correction too):* the node holds IMU messages back while no scan waits, and took a scan that begins before the last one ended for already registered. On a robot whose scans overlap, the IMU samples it needs would have
  been held until the next scan. Corrected, with a test.
- The CPU times and poses of earlier simulated runs include these waits; they are not measured again. Not measured on a Jetson or a robot.

**How little CPU is enough? Definition, written before the runs (2026-12-29).** The node with every memory setting and Nav2, on the stored map of `branches2`, now at real time, 240 s of goals and the rest of the lap. The node and Nav2 share one
cgroup that gets a fixed CPU time per 10 ms: 0.5, 0.35, 0.3, 0.25 and 0.2 of one core of this PC (Xeon, 2.3 GHz), and no limit. Simulator and measuring scripts are outside it. A level *keeps up* if every goal is reached without a
collision, no scan is dropped, the collision monitor never stops the robot for a missing pose, and after 10 s the newest pose in TF is never more than 0.3 s old. The lowest level that keeps up and the highest that does not are driven
a second time. A run whose Nav2 does not start because it came up before the simulated clock is repeated. Below one core this is about a slower core, but not a slower memory or another processor: it shows the margin, not that a certain board is enough.

**Result (2026-12-29): 0.6 of a core is enough here, 0.5 only sometimes.** Two runs at a time, about 285 simulated seconds and 260 m each. Every level defined before failed at first, so 0.6, 0.75 and 1 were added:

| CPU time for node and Nav2 together | goals | stops by the monitor | scans dropped | newest pose, oldest value, s | adding the session, s | keeps up |
|---|---|---|---|---|---|---|
| no limit | 10 of 10 | 0 | 0 | 0.12 | 8 | yes |
| 1 core | 10 of 10 | 0 | 0 | 0.12 | 9 | yes |
| 0.75, two runs | 10, 10 | 0, 0 | 0, 0 | 0.12, 0.12 | 11, 10 | yes, yes |
| 0.6, two runs | 10, 10 | 0, 0 | 0, 0 | 0.20, 0.20 | 16, 14 | yes, yes |
| 0.5, two runs | 9, 10 | 4, 0 | 0, 0 | 0.40, 0.22 | 19, 17 | **no**, yes |
| 0.35 | 6 of 10 | 38 | 0 | 0.80 | 29 | no |
| 0.3 | 6 of 10 | 80 | 0 | 1.51 | 35 | no |
| 0.25 | 5 of 10 | 94 | 0 | 4.70 | 34 | no |
| 0.2 | 0 of 20 | 19 | 60 | 6.00 | 18 | no |

- Without a limit node and Nav2 take 0.27 s of CPU time per second (0.17 and 0.09). They need about twice that to be in time, because the work comes in bursts. There was no collision at any level: with too little the robot stops and stands.
- *Every core slower, but four of them:* the same drive without a limit, simulated faster. At 3 and 4 times real time, simulator on the same four cores, it keeps up (10 of 10 goals, no stop, no scan dropped, poses at most 0.12 and
  0.21 simulated seconds old). Asked for 5 times real time the simulator reached 4.4, still without a stop. So four cores with a quarter of the speed of these should do for this sensor. Nav2 took less CPU time per simulated second in these runs
  (0.03), as part of its work goes by the real clock.
- Not as planned: in some runs Nav2 gave up at the start because it was up before the simulated clock (as foreseen), so it was then held until the clock ran, and node and Nav2 started with 0.5 of a core until the robot was located. A first series at 3, 4 and 6 times real time started
  like that as well, dropped 20 to 49 scans in its first 30 s for that reason and was repeated without it.
- One simulated Livox Mid-360 (10 scans a second) in one building, 5 minutes per run, `odometry_threads: 1`. Memory speed, cache and instruction set of a small computer are not in it. Not measured on a Jetson or a robot.

**All of it with one argument (2026-12-30).** `small_computer:=true` for `lifelong.launch.py` loads `config/small_computer.yaml` after the user's file and sets one malloc arena. `compact_local_map` is new, so that the
odometry's file need not change. On one simulated drive of 150 s a node started like that and one with every setting given by hand wrote byte-identical odometry and had 185 and 184 MiB at most while driving. Without the argument all of
these parameters are as before. `detect_changes`, which the two-hour runs had on, is not in the file: it changes the map and saves nothing.
