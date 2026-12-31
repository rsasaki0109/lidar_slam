# The false loop at the end of a 98 min drive

Written before any run with the gate on. Preset: `lidarslam_mid360_rko_graph_walking.yaml`.

## What happened

NCLT 2012-02-02, minute 97.5: submap 3995 was joined to submap 104 at 6.5 m; by the ground truth they are 25.5 m apart, on two
parallel stretches. The odometry had drifted by about 30 m, so the wrong stretch was the near one. The live pose jumps by 23 m and the
finished trajectory bends (5.15 m). The checks let it pass: fitness 0.85 (limit 1.0), and the drift check allows
0.5 m + 2% of the travel, which is 122 m after 6.1 km. Its neighbours' registrations gave corrections of 40, 14, 7.6 and 9.5 m
with fitness 1.0 to 4.6; no other one passed.

## What separates it

- Overlap (share of the aligned points with a target point within 0.5 m; computed already, check off in this preset):
  this loop 0.487. The other 129 loops of the two long drives: at least 0.685. Accepted registrations of the
  short sessions, 2416 with ground truth, none wrong by more than 3 m: 1 below 0.6 (0.521), 1% point 0.708.
- A second registration near by that agrees: none for this loop, but also none for 3 right loops of 130.

So `loop_min_overlap_ratio: 0.6`. The 0.76 of other presets would also refuse about ten right loops here.
There is one wrong loop to go by, so what follows matters more than the choice.

## Rule

The gate goes into the preset if all of this holds, off against on:

1. 2012-02-02: the wrong loop is gone and the finished 3D error is at least 20% smaller; 2012-01-08: finished files byte-identical.
2. Two long drives not run before, 2012-01-22 and 2012-05-26: finished and live 3D error at most 5% larger on each; every
   loop refused is reported with its distance error against the ground truth.
3. MapsHD (the walking MID-360 this preset is for), every trial of the scenarios that can be fetched: finished error at most
   2% larger on each, loops refused reported.

Limits stay as written. If (2) has no wrong loop in it, it says that the gate does no harm, not that it helps again.
