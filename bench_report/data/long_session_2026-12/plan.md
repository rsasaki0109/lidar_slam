# Long sessions that get slower

Log: the whole of NCLT 2012-02-02 (98 min, one robot over one campus), odometry `rko_lio_nclt.yaml`,
backend `lidarslam_mid360_rko_graph_walking.yaml`, into an empty store, 4 cores, `soak.py`.

Before: at minute 50, back on roads it had driven, a scan took 133 ms on average and up to 3 s, with 100 ms
between scans. (Another job had the other cores.) Cause: each new loop solved the whole pose graph again from the
odometry's poses for the live correction, so the cost of a loop grew with the drive.

Change: the live correction starts from the solution of the one before.

Written before the changed build was measured. It stays if
1. the finished map and pose graph (`map.pcd`, `pose_graph.g2o`, `loop_edges.csv`) are byte-identical: they are solved
   from the odometry's poses at the end as before;
2. the live position (`trajectory_causal.tum`) differs by at most 5 cm at the 95th percentile, and its error against
   the ground truth is no more than 1 cm larger;
3. the pose graph's share of the time over the last 30 minutes of data falls by at least half.

## What the first change left (added while the changed build was at minute 75)

The graph's share fell to nothing (1 of 1923 samples), and minute 73 still took 198 ms per scan (207 before): **the cause
above was not the main one.** 94% of the time is the registration of loop candidates. The search starts them at the
odometry's poses; the corrections they come back with grow from 0.3 m (median) in the first submaps to 20 m after 70
minutes, up to 116 m, and an alignment that starts that far off runs through its steps for up to 7 s to be refused: between
submaps 2710 and 2950 no loop was found.

`loop_search_from_optimized_poses` (exists, off by default) starts them where the loops so far have put the robot. It changes
which loops are found and so the map. Written before its result was seen, at minute 33 of its run: it goes into the
parameter files for live sessions if, on this log,
1. no minute from 40 on takes more than 100 ms per scan and the mean of minutes 60 to 98 falls by at least half;
2. the finished trajectory's error (3D and across, `ate.py`) is not larger than without it;
and, on at least five other NCLT sessions of these stores' windows (short), the finished error is not more than 5% larger in any.

## Results

| | before | first change | both changes |
|---|---|---|---|
| wall time per scan, mean of minutes 41-60 / 61-80 / 81-98 [ms] | 44 / 108 / 56 | 24 / 102 / 40 | 26 / 37 / 32 |
| worst minute from 40 on [ms] | 327 | 346 | 82 |
| longest single scan [s] | 12.4 | 13.9 | 4.6 |
| live correction at most behind [s] | 478 | 489 | 4.7 |
| loops | 71 | 71 | 111 |
| finished error 3D / across [m] | 5.15 / 4.98 | 5.15 / 4.98 | 1.02 / 0.70 |
| live error 3D / across [m] | 1.94 / 1.61 | 2.04 / 1.73 | 1.39 / 1.14 |
| memory at the end of the drive [MiB] | 530 | 576 | 581 |

The first 60 minutes "before" shared the cores with other work, so their gain is overstated. The other two ran partly side by side.

**First change (resumed solution): kept, although it failed rule 2 as written.** Files identical, and the graph's share went from
about 26% (minutes 43-49) to nothing. The live positions differ by 4.8 cm at the 95th percentile, but the live error grew by 10 cm, more than the
1 cm allowed. The rule compared more than it should have: a live correction applies when its computation is done, so it
moves with the wall time of the run. Both runs make the same jump of 23 m at the end, from the wrong loop 104-3995, one of
them 4 s earlier, and those 4 s are the difference. Otherwise each correction seen at a submap in the second run is
within 2 cm of one of the first.

**Second change (`loop_search_from_optimized_poses`): passes**, on this log and on seven short sessions (every third of store F):

| | loops off, on | finished error 3D [m], off, on |
|---|---|---|
| 2012-01-15 | 0, 0 | 0.342, 0.342 |
| 2012-02-05 | 6, 7 | 0.521, 0.474 |
| 2012-03-25 | 5, 5 | 0.634, 0.634 |
| 2012-05-26 | 6, 6 | 0.327, 0.327 |
| 2012-08-20 | 3, 3 | 0.500, 0.501 |
| 2012-11-04 | 6, 5 | 0.459, 0.443 |
| 2012-12-01 | 1, 1 | 0.544, 0.543 |

One long log. The wrong last loop is gone in it, which is part of the gain in the finished error. Not run again: the MapsHD recordings the
preset was chosen on. Still there: single scans that wait up to 4.6 s when the loop search runs in line (`run`, `replay` without
real time); played live it runs beside the scans.

## A second long drive, and played at the speed of the sensor (rule written before either was run)

- **Second drive**: the whole of NCLT 2012-01-08, the first session of the dataset, taken for that and not for a result. Same
  build, the walking preset with `loop_search_from_optimized_poses` off and on, as fast as it goes, side by side. It holds if with it on
  the finished error (3D) is not more than 5% larger, no minute takes more than 100 ms per scan, and the live correction comes at most
  30 s late.
- **Real time**: 2012-02-02 played at the speed of the sensor (`replay(realtime=True)`, the loop search beside the scans), off
  and on, side by side on 4 cores. It holds if with it on 99% of the poses come less than 100 ms after their scan
  could have been handled, and the finished error (3D) is at most 5% above the 1.02 m of the run above.

If the second drive's error or the real-time run fails, the preset goes back to the odometry's poses.

### The second drive: the preset change fails and is withdrawn

| 2012-01-08, 94 min | off | on |
|---|---|---|
| finished error 3D / across [m] | 2.33 / 1.18 | **5.59 / 3.02** |
| worst minute [ms per scan] | 1015 | 875 |
| longest single scan [s] | 35.0 | 22.7 |
| live correction at most behind [s] | 718 | 606 |

All three parts of the rule fail: the error more than doubles and the time stays. The large gain on the first drive was that drive's.
`lidarslam_mid360_rko_graph_walking.yaml` is as it was. The real-time run of that setting was stopped, since it no longer had a use.

## Third change: a search that stops at the correspondence distance

small_gicp's KD tree looks for the nearest point however far it is, and the registration then drops every pair farther than 0.5 m.
A source point 20 m from the target has nothing near to prune with and walks most of the tree, in each of up to 100 steps.
`BoundedKdTree` (`registration_factory.hpp`) starts the search with the 0.5 m as the best so far: same order of nodes, same
pairs, so the same alignment to the bit. Written before it was built. It stays if, on both drives with the preset as it was,

1. `map.pcd`, `pose_graph.g2o`, `loop_edges.csv` and the optimized trajectory are byte-identical to before;
2. no minute takes more than 100 ms per scan, and the live correction comes at most 30 s late;

and it is then played in real time (2012-02-02): 99% of the poses within 100 ms.

### Result: (1) and (2) hold on both drives

| | 2012-01-08, before -> after | 2012-02-02, before -> after |
|---|---|---|
| `map.pcd`, `pose_graph.g2o`, `loop_edges.csv`, optimized trajectory | identical | identical |
| wall time per scan, mean of minutes 61-80 [ms] | 118 -> 22 | 102 -> 35 |
| worst minute [ms per scan] | 1015 -> 79 | 346 -> 80 |
| longest single scan [s] | 35.0 -> 1.7 | 13.9 -> 2.0 |
| live correction at most behind [s] | 718 -> 1.8 | 489 -> 2.5 |

"Before" has the first change in it. So this was the main cause. Memory is not changed: about 580 MiB at the end of either drive.
The errors of the finished trajectories (2.33 and 5.15 m) are as before; on 2012-02-02 the last loop is wrong.

### Real time: holds on both drives

Both played at the speed of the sensor, at the same time on one machine (`realtime.py`), preset as it was:

| | 2012-01-08, 94 min | 2012-02-02, 98 min |
|---|---|---|
| poses | 56,330 | 59,176 |
| later than the earliest: median / 99% / max [ms] | 15 / 41 / 73 | 17 / 44 / 93 |
| poses within 100 ms | all | all |
| live correction at most behind [s] | 2.0 | 2.3 |
| peak memory of the process [MiB] | 1335 | 1267 |

`map.pcd`, `pose_graph.g2o`, `loop_edges.csv` and the optimized trajectory are byte-identical to the fast playback's.
There was no real-time run of the code before the fix, so this says that it keeps up now, not that it did not before.

On 2012-02-02 the live pose jumps by 23 m at minute 97.5, when the last loop comes in. It did so before the fix as well
(minute 97.6). The ground truth ends at about that time, so the worst live error reads 5 or 26 m depending on which side of
the end the jump falls.
