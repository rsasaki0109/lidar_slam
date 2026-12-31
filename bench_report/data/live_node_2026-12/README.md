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
