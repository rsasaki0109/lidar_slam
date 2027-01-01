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
comparable. One drive; none of these was run in the live node with the limit.

## Notes

"Late" and "behind" are measured from the fastest pose of the run. Both runs gave 46,814 poses for the
46,816 scans. One drive, one machine; no Jetson was measured.

`lidarslam_long_running.yaml`, loaded after the preset, already turns the writing off.

To repeat it, in a container of the image with this directory at `/ros`, the converted session
(`scripts/convert_nclt_session.py`) at `/bag` and an empty `/out`:

```bash
bash /ros/run.sh 100 publish_map_to_odom_tf:=true [use_save_map_in_loop:=false]
python3 lag.py OUT_DIR ...               # lateness, CPU, memory
python3 live.py BENCH_DIR OUT_DIR ...    # error; BENCH_DIR as in ../loop_search_optimized_2026-12/score.py
```
