# Correcting the pose while driving without waiting for a loop (2026-12)

## Finding

`live_joint_registration` (off by default) registers every new submap with all earlier ones of the same place while the
robot drives, as GLIM's global mapping does. The live pose, `map -> odom`, is then corrected as soon as the robot is back.

- **It helps where the odometry has drifted.** In 25 fresh simulated drives the median error of the live pose fell in
  four of five families, and no drive became worse by more than 2 cm.
- **It does not wait for the loop search.** On bodleian-library-02 a height drift of 3 m was gone 14 s earlier than with
  the loops alone (an earlier version of this note said about 30 s, which was wrong).
- **On real recordings with a good odometry it changes little.** Two sequences came out at 0.144 instead of 0.135 m and
  0.131 instead of 0.133 m. On keble-college-05 it was worse, 0.069 instead of 0.052 m.
- **The goal set beforehand is not fully met:** in the family `crossing` nothing improved.

The final map does not change; for that there is [`joint_registration`](joint-registration-2026-12.md).

## Using it

```bash
python3 -m lidarslam live <log> --odometry-params <file> --backend-params <file> --out <dir> --realtime \
  -p live_joint_registration:=true
```

In ROS 2 the [lifelong node](https://github.com/rsasaki0109/lidar_slam/blob/develop/ros/lidarslam_lifelong/README.md#corrections-without-a-loop) takes it from its backend
parameter file. The older `graph_based_slam` node does not have it. It cannot be combined with `drop_covered`. The
`joint_registration_*` parameters apply.

## Results

All numbers are errors of the pose that was known when the robot was there, not of the map corrected afterwards. So the
drift on the way out counts in full, and even a perfect correction on the return leaves much of the RMSE.

Simulation (`tools/low_overlap_loop_bench/live.py`, seeds 520-524), median in metres, start-aligned:

| Family | odometry | loops | loops + live | low-overlap loops | low-overlap loops + live |
|---|---|---|---|---|---|
| crossing | 0.447 | 0.447 | 0.447 | 0.447 | 0.447 |
| backside | 0.234 | 0.234 | **0.174** | 0.163 | **0.159** |
| retrace | 0.490 | 0.479 | **0.415** | 0.398 | 0.398 |
| aisles | 0.189 | 0.189 | **0.146** | 0.138 | **0.129** |
| aisles_long | 0.493 | 0.425 | **0.228** | 0.330 | **0.258** |

At the end of the drive, where the robot is back, the median fell from 0.300 to 0.056 m (backside) and from 0.359 to
0.045 m (aisles_long). In `retrace`, where a loop is found anyway, it rose from 0.076 to 0.087 m, by up to 5 cm in one drive.

Oxford Spires, ATE RMSE in metres:

| Sequence | odometry | loops | loops + live | s per update, mean (largest) |
|---|---|---|---|---|
| blenheim-palace-05 | - | **0.135** | 0.144 | 0.05 (0.18) |
| observatory-quarter-01 | - | 0.133 | **0.131** | 0.10 (0.36) |
| bodleian-library-02 (development) | 0.790 | 0.462 | **0.435** | 0.05 (0.39) |
| keble-college-05 (development, no loop search) | **0.052** | - | 0.069 | 0.14 (0.44) |

A new submap comes about every 1.5 s, so one or two CPU threads keep up.

Measured again on 2027-01-01, after merging newer loop-search settings: every value is the same within 2 mm, except
bodleian-library-02 with the loops alone, 0.451 instead of 0.462 m. There the loop search now stays within 6 s of the
drive; before, it fell 11 minutes behind. Results of this and of the other Oxford Spires tables:
`bench_report/data/accuracy_after_merge_2027-01-01/`.

## How it works

`core/include/graph_based_slam/live_joint_registration.hpp`, with the pairs and costs of `joint_registration.hpp`.

- A new submap is paired with up to four earlier ones whose surfaces it sees, and only these pairs are linearized. Older
  pairs are linearized again once their submaps have moved 3 cm or 0.2 deg against each other.
- Only places the robot has come back to are paired: at least 15 m more travel than the straight way. Pairs along a drive
  out repeat the odometry and add the LiDAR's own errors: they had made the height drift on bodleian-library-02 half as
  large again.
- It has its own worker. A loop takes part once the search has found it. If it contradicts the map by more than 1 m,
  all pairs are chosen again from the poses the loops give.
- The elevation offset of the beams is estimated along with the poses.

## Limits

- Two real sequences that were not used for development, of one sensor. Both had been run once before a last change, which
  only makes loops count earlier; the results were the same within 0.2 mm.
- Drift of more than about 2 m can pair the wrong surfaces. There is no check as at the end of `joint_registration`.
- Played from recordings with the measured computing time. The threads were tested on small logs, but not with a robot
  or a ROS 2 node.
- The pose jumps when a correction comes, as it does after a loop.

Plan with all changes made on the way, raw results: `bench_report/data/live_joint_registration_2026-12-31/`.
