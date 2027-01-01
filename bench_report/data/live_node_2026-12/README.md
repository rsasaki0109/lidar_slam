# The live ROS 2 node on a 78-minute drive (2026-12-31)

## Before the fix

NCLT 2012-09-28 (46,816 scans, 5.5 km) played at real time into `online_node` (RKO-LIO) and
`graph_based_slam_node` with the walking preset, in the Jazzy image that CI built from `596a8e0`,
on x86-64 (4 cores). Both runs were played at the same time, so each had the other's load.

| | preset as it is | `use_save_map_in_loop: false` | offline pipeline |
|---|---|---|---|
| live pose late, median / 99% / most | 21 / 64 / 198 ms | 20 / 66 / 279 ms | |
| scans dropped (queue full) | 0 | 0 | |
| corrections behind, median / 90% / most | **119 / 466 / 670 s** | **1.5 / 4.0 / 12.7 s** | at most 2.2 s |
| corrections that came after the drive ended | 43 of 301, the last 549 s after | 0 | |
| `/map_save` after the drive | 526 s | 15 s | |
| 3D error of the corrected live pose | 1.81 m | 1.62 m | 1.61 m |
| `graph_based_slam_node`: CPU, memory at most | 61% of a core, 483 MiB | 24%, 426 MiB | |

- **The finished result is the same to the byte** in all three: loop edges (74), pose graph and
  trajectory. Only when it is ready differs.
- **Writing the map after every loop causes the lag.** The preset leaves `use_save_map_in_loop` at
  its default, on. The graph changed 301 times (loops added or replaced), and each time the whole
  map was written before the next loop was looked for; near the end that took 11 to 18 s.
- The live pose itself is on time in both. What is late is the map -> odom correction: the two runs'
  corrected poses differ by up to 4.2 m, and by more than 1 m for 15% of the scans.

## After the fix

`use_save_map_in_loop` now writes the map of the latest loop when no submap waits to be searched,
and in at most a tenth of the time (`loop_map_save_throttle.hpp`). The same drive again, both runs
at the same time, with `graph_based_slam` built from the changed source in the same image:

| | preset (writes in the loop) | `use_save_map_in_loop: false` |
|---|---|---|
| live pose late, median / 99% / most | 15 / 53 / 163 ms | 15 / 56 / 175 ms |
| scans dropped (queue full) | 0 | 0 |
| corrections behind, median / 90% / most | **1.4 / 6.1 / 10.5 s** | 1.1 / 2.3 / 7.8 s |
| corrections that came after the drive ended | 0 | 0 |
| map writes, the last `/map_save` included | 39 (was 302) | 1 |
| `/map_save` after the drive | 15 s | 15 s |
| 3D error of the corrected live pose | 1.62 m | 1.61 m |
| `graph_based_slam_node`: CPU, memory at most | 25% of a core, 462 MiB | 21%, 405 MiB |

- The finished loop edges, pose graph and trajectory are again the same to the byte.
- While loops were being found, the map on disk was written again every 10 s early in the drive
  and about every 100 s at its end. If the node dies, the loops since then are missing from it.

## With less CPU

The same drive and build with the preset, each of the two nodes held to a share of one core
(`slow.sh`), both runs at the same time (2027-01-01):

| | no limit (above) | 50% of a core | 33% of a core |
|---|---|---|---|
| live pose late, median / 99% / most | 15 / 53 / 163 ms | 36 / 189 / 2032 ms | 48 / 4977 / 5248 ms |
| scans dropped (queue full) | 0 | 0 | **131** |
| corrections behind, median / 90% / most | 1.4 / 6.1 / 10.5 s | **26 / 78 / 119 s** | **113 / 301 / 413 s** |
| corrections that came after the drive ended | 0 | 0 | 31 of 310, the last 174 s after |
| map writes, the last `/map_save` included | 39 | 16 | 10 |
| `/map_save` after the drive, what still waits included | 15 s | 28 s | 224 s |
| 3D error of the corrected live pose | 1.62 m | 1.64 m | 1.85 m |
| finished loops, pose graph and trajectory | reference | the same to the byte | differ (scans were dropped) |

- **50% is enough for the odometry, not for prompt corrections.** They fall behind where the drive
  returns to known places and catch up in between.
- **33% is too little for the odometry as well**: poses were over 1 s late for 6% of the scans, and
  its queue overflowed.
- This is not a Jetson. The limit covers all threads of a node together, so it is harsher than
  several slow cores; memory speed and ARM are not covered.

**Where the time goes** (sampled in the offline pipeline, which finds the same loops): 78% of the
loop search is small_gicp's alignment, about a quarter of that for the covariances. At known places every
submap is searched, with up to three candidates. 939 searches found a loop; 638 of those were set
aside for a better one nearby, and 74 loops remain at the end.

**Fewer searches**, offline on the same drive (`candidates.py`), with parameters that exist already:

| | as it is | every 2nd submap | every 3rd submap | 1 candidate instead of 3 |
|---|---|---|---|---|
| 3D error, live / finished | 1.61 / 0.97 m | 1.60 / 0.97 m | 1.60 / 0.96 m | 1.59 / 0.98 m |
| loops at the end | 74 | 72 | 74 | 71 |
| CPU per scan, odometry included, mean of the ten busiest minutes | 62 ms | 48 ms | 41 ms | 43 ms |

The first column ran earlier, with more threads and another load, so its CPU is only roughly
comparable. One drive.

**Fewer searches only while many wait.** `loop_search_backlog_stride` (3 in the walking preset)
searches every 3rd submap while more than 10 wait. With no limit at most 8 waited, so a computer that
keeps up is not affected. The same drive and limits with it, both runs at the same time again
(2027-01-01):

| | 50% before | 50% now | 33% before | 33% now |
|---|---|---|---|---|
| corrections behind, median / 90% / most | 26 / 78 / 119 s | **13 / 16 / 22 s** | 113 / 301 / 413 s | **16 / 23 / 41 s** |
| corrections that came after the drive ended | 0 | 0 | 31 | **0** |
| `/map_save` after the drive, what still waits included | 28 s | 29 s | 224 s | **47 s** |
| corrections | 301 | 275 | 310 | 220 |
| loops at the end | 74 | 72 | 73 | 74 |
| 3D error, live / finished | 1.64 / 0.97 m | 1.62 / 0.97 m | 1.85 / 1.01 m | 1.61 / 0.96 m |
| live pose late, median / 99% / most | 36 / 189 / 2032 ms | 32 / 87 / 262 ms | 48 / 4977 / 5248 ms | 49 / 1681 / 4431 ms |
| scans dropped (queue full) | 0 | 0 | 131 | 0 |

- The corrections no longer pile up. About 10 submaps still wait at known places, because up to that
  number every submap is searched: that is the 13 to 16 s.
- **33% is still too little for the odometry**: 1.6% of its poses were over 1 s late. The change
  does not touch the odometry, which has its own limit, so its better numbers here may be chance: one
  run each.
- While submaps wait, the result depends on the speed of the computer, so it can differ from run to run.

## One thread for the odometry

RKO-LIO spreads the registration of each scan over all cores (`max_num_threads: 0`, here 4). Splitting
and collecting the work costs CPU, which a node held to a share of one core cannot spare. The poses
are the same to the last digit with 1 and 4 threads (all 46,814 poses compared). The whole drive again
with each node at 33%: the second and third column ran at the same time (2027-01-01), the first is the
earlier run with the settings of the second.

| | 4 threads, earlier ("33% now" above) | 4 threads | `max_num_threads: 1` |
|---|---|---|---|
| live pose late, median / 99% / most | 49 / 1681 / 4431 ms | 52 / 4914 / 5233 ms | **39 / 1678 / 4238 ms** |
| poses over 0.2 s / over 1 s late | 3.7 / 1.6% | 14.5 / 9.5% | **3.3 / 1.6%** |
| scans dropped (queue full) | 0 | 144 | **0** |
| `online_node`, CPU time | 818 s | 974 s | 829 s |
| corrections behind, median / 90% / most | 16 / 23 / 41 s | 17 / 24 / 33 s | 17 / 27 / 40 s |
| `/map_save` after the drive | 47 s | 49 s | 43 s |
| loops at the end | 74 | 73 | 74 |
| 3D error, live / finished | 1.61 / 0.96 m | 1.75 / 1.04 m | 1.67 / 0.97 m |

**With 4 threads the two runs differ a lot**, and one was as good as the run with 1 thread. So a hard
part (140 s from 1180 s on, `ros2 bag play --start-offset`) was played three more times, `online_node` alone at 33%, always 1 and 4 threads at once:

| | 4 threads | 1 thread |
|---|---|---|
| poses over 1 s late | 40 / 35 / 41% | **0 / 0 / 0%** |
| most late | 5.2 / 3.6 / 4.6 s | **0.9 / 0.7 / 0.8 s** |
| `online_node`, CPU time | 36.5 / 35.0 / 36.5 s | 30.5 / 29.1 / 30.4 s |

- **1 thread is better when CPU time is what is short.** It needs 15 to 17% less.
- **It does not make 33% enough**: the worst stretch (from 1990 s on) was still up to 4.2 s late.
- **With enough CPU, 4 threads are faster**: without a limit the same hard part was 14 ms late at the
  median and 31 ms at 99%, and 19 and 41 ms with 1 thread. So the default stays 0.
- The limit counts all threads of a node together. A computer with several slow but free cores was
  not measured; there more threads may still be better.

## Notes

"Late" and "behind" are measured from the fastest pose of the run. Both runs gave 46,814 poses for the
46,816 scans. One drive, one machine; no Jetson was measured.

`lidarslam_long_running.yaml`, loaded after the preset, already turns the writing off.

To repeat it, in a container of the image with this directory at `/ros`, the converted session
(`scripts/convert_nclt_session.py`) at `/bag` and an empty `/out`:

```bash
bash /ros/run.sh 100 publish_map_to_odom_tf:=true [use_save_map_in_loop:=false]
RKO='max_num_threads: 1' bash /ros/run.sh ...   # with another RKO-LIO parameter
bash slow.sh CONTAINER 33                # on the host, right after the start: limit both nodes
python3 lag.py OUT_DIR ...               # lateness, CPU, memory
python3 live.py BENCH_DIR OUT_DIR ...    # error; BENCH_DIR as in ../loop_search_optimized_2026-12/score.py
```
