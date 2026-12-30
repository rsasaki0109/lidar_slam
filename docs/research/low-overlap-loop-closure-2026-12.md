# Closing loops where the two views share little (2026-12)

## Finding

A place seen again from another side shares little with the first view: the other corridor of a junction, the other
face of a rack. Loop searches usually accept a loop by how closely *all* points of one cloud lie on the other, and a
right loop fails that test when most points have nothing to lie on.

`low_overlap_loop_closure` (off by default) asks something else: is anything in one view *contradicted* by the other?
In 30 simulated drives whose only loop shares 12 to 50 % of the view:

![Drives closed and drives with a wrong loop, per method](../assets/images/low_overlap_loops_bars.png)

- It closes 22 of 30 with no wrong loop. The published acceptance rules of LIO-SAM and KISS-Matcher-SAM and this
  repository's present search close 0 or 1. The median error of the drive's end falls from 0.50 to 0.08 m.
- **The gain is in the acceptance, not in finding the pose.** The present search without its fitness gate closes 20 of
  30, and in the junctions more than the new one (12 against 7 of 15). But it also closes a wrong loop in the other 10.
- **Look-alike aisles defeat it.** After a longer drive through equal aisles it closed a wrong loop in 8 of 8 drives,
  worse than the present search. With `loop_prune_inconsistent` it was 2 of 8 on fresh drives, as many as the present
  search ([below](#look-alike-aisles)).
- **On three real recordings it closes as many low-overlap loops as the present search with a retuned fitness limit, not
  clearly more, but with far fewer wrong ones** ([below](#real-recordings)). With its default limits it closes 17 of 24,
  and nothing wrong in 120 short drives; the other methods with their published limits close 1 or 2 of 24. The
  criterion set beforehand, 1.5 times the best other method, is **not** met.
- Loop modules were compared, not the complete systems.

![Walls of the first and last metres of two drives, per method](../assets/images/low_overlap_loops_maps.png)

Each row is the drive with the largest odometry error among those the new search closes.

## The rule

`core/include/graph_based_slam/low_overlap_loop.hpp`. Each piece of upright surface of either view, seen from the
other view's sensor, is one of three things:

| | | |
|---|---|---|
| matched | a surface lies there and faces the same way | evidence for the loop |
| contradicted | the other view's rays passed through it | evidence against |
| unseen | hidden, or out of the field of view | says nothing |

Unseen pieces do not count, so little overlap is no penalty. The facing keeps the two sides of a wall apart. A pose is
searched over the window the drift allows (x, y, yaw), refined point to plane, and accepted if

- at least 60 pieces match, and 95 % of the matched and contradicted ones match;
- the matches hold the pose in every direction (information ratio at least 0.1);
- no other pose in the window explains the views nearly as well (runner-up at most 0.85 of the score);
- the correction is one the odometry could need after that much driving.

Reasoning with free space is not new, nor is registration at low overlap (3DLoMatch is a public benchmark for it, of
indoor RGB-D fragments). What is measured here is this combination as the acceptance of a LiDAR loop.

## The comparison

`tools/low_overlap_loop_bench`: upright boxes and cylinders, a MID-360-like field of view, 2 cm range noise, and an
odometry that is the truth plus drift (1 % scale, 0.03 deg/m heading, 1 sigma per drive). Every method gets the same
odometry, clouds, candidate places and pose graph; only alignment and acceptance differ. The rules of LIO-SAM and
KISS-Matcher-SAM were taken over with their published values.

The drives, scores and the reading were
[written down](https://github.com/rsasaki0109/lidar_slam/blob/main/bench_report/data/low_overlap_loops_2026-12-29/plan.txt)
before the held-out seeds were run; all four criteria are met. A loop is wrong if it is more than 0.5 m or 5 deg off. A
drive is closed if it has a right loop and no wrong one.

Drives closed / drives with a wrong loop:

| | overlap | present search | NDT 5 m | LIO-SAM's rule | KISS-Matcher-SAM's rule | present, no fitness gate* | **low overlap** |
|---|---|---|---|---|---|---|---|
| junction, other corridor | 12–20 % | 0 / 0 | 0 / 0 | 0 / 0 | 0 / 2 | **12** / 3 | 7 / **0** (of 15) |
| other side of the racks | 22–50 % | 0 / 0 | 0 / 0 | 1 / 7 | 0 / 0 | 8 / 7 | **15 / 0** (of 15) |
| control: same way again | 90–95 % | 8 / 0 | 6 / 2 | 8 / 0 | 4 / 3 | 8 / 0 | 8 / 0 (of 8) |
| ends in the next, equal aisle | 15–19 % | 0 / 0 | 0 / 0 | 0 / 8 | 0 / 0 | 1 / 7 | 1 / 0 (of 8) |
| 70° field of view, return the other way | 0 % | 0 / 0 | 0 / 0 | 0 / 0 | 0 / 0 | not run | 0 / 0 (of 3) |

\* Added after the held-out results were seen, on the same seeds.

KISS-Matcher without its 55 % overlap gate gives the same numbers as with it: at this overlap it finds too few inliers.
It is made for global registration and gets no benefit here from the odometry's guess. MapClosures was tried and left
out, because it failed in the control too, so its use here probably does not suit it.

With every gate of every method removed, small_gicp from the odometry's pose is right at the end of 14 of 15 junction
drives and 8 of 15 rack drives (`without_gates.jsonl`).

## Look-alike aisles

`aisles_long` drives a longer way round a hall of equal aisles, with more drift, so that the wrong aisle is within reach
(seeds 100 to 107). The views then fit the wrong aisle as well as the right one, and nothing in the two clouds tells
them apart.

| | drives closed | drives with a wrong loop | right / wrong loops |
|---|---|---|---|
| present search | 5 of 8 | 3 | 5 / 3 |
| NDT 5 m | 1 of 8 | 7 | 2 / 9 |
| LIO-SAM's rule | 0 of 8 | 8 | 7 / 24 |
| KISS-Matcher-SAM's rule | 0 of 8 | 0 | 0 / 0 |
| **low overlap** | 0 of 8 | **8** | 17 / 8 |

The existing `loop_prune_inconsistent` drops a loop the others disagree with. On eight fresh drives (seeds 200 to 207,
run after the results above were seen):

| | drives closed | drives with a wrong loop | right / wrong loops | median position error |
|---|---|---|---|---|
| odometry | 0 of 8 | 0 | 0 / 0 | 0.25 m |
| present search | 6 of 8 | 2 | 6 / 2 | 0.16 m |
| present, no fitness gate | 0 of 8 | 8 | 14 / 23 | 0.28 m |
| low overlap | 1 of 8 | 7 | 14 / 11 | 0.82 m |
| low overlap + pruning | 6 of 8 | 2 | 14 / 3 | 0.11 m |

Pruning lost no right loop here and changed nothing in the other drives of the first table. It fails where wrong loops
are as many as the right ones or more, and it cannot help a drive with a single loop. So turn it on together with
`low_overlap_loop_closure`, and even then expect wrong loops among look-alike aisles.

## Real recordings

["Annotated ground truth for LiDAR SLAM loop closures"](https://zenodo.org/records/18527593) (CC BY 4.0): a handheld
MID-360 in a city centre, with loops aligned by hand and refined by ICP. Many join the two sides of a wide street.
Every annotated loop becomes a short drive (`real.py`): 15 s of walking at either end, the later end off by the drift the
recording's own odometry gathered since the annotated loop before it. In a second drive the later end is a place at
least 100 m away ("elsewhere"), so that any loop is wrong.

The [plan](https://github.com/rsasaki0109/lidar_slam/blob/main/bench_report/data/low_overlap_loops_2026-12-29/plan_real.txt)
and all limits were committed before the evaluation. Recording 0013 (14 loops) was for development: there the
default limits of the new search closed only 2 of 12 low-overlap loops, so a second setting for streets was chosen
(`low_overlap_min_explained` 0.75, `low_overlap_min_information_ratio` 0.03), and for the others a fitness limit.
Evaluation is 0014, 0022 and 0011 (60 loops). Drives closed / drives with a wrong loop:

| | overlap below 0.5 (of 24) | overlap 0.5 and more (of 36) | elsewhere, wrong (of 60) |
|---|---|---|---|
| **low overlap, default limits** | **17 / 0** | 36 / 0 | **0** |
| low overlap, limits for streets | 22 / 1 | 36 / 0 | 3 |
| present search | 1 / 0 | 18 / 0 | 0 |
| present search, fitness limit from 0013 | 20 / 1 | 36 / 0 | 21 |
| LIO-SAM's rule | 2 / 0 | 21 / 0 | 0 |
| LIO-SAM's rule, fitness limit from 0013 | 11 / 2 | 29 / 4 | 1 |
| KISS-Matcher-SAM's rule | 2 / 0 | 32 / 0 | 0 |
| KISS-Matcher, no overlap gate | 2 / 0 | 33 / 0 | 0 |

- Criterion 1, the street limits close at least 1.5 times as many low-overlap drives as the best other method: **not
  met**, 22 against 20.
- Criterion 2, a wrong loop in at most 5 % of the drives: met, 4 of 120. The present search with the retuned limit has 22.
- What separates the two is therefore not the right loops but the wrong ones. That reading, and the one of the default
  limits, was made after the results were seen.
- Loops with much drift are few: 7 of the 24 start off by 0.5 m or more. Of these the default limits close 5, the street
  limits 5 (one wrong), the retuned present search 3 (one wrong). In the others an alignment that hardly moves is right.

**The limits for streets are not for look-alike places.** On the simulated drives above they close wrong loops in 6 of 8
drives of equal aisles (default: 0) and 4 of 15 junctions (default: 0). The defaults stay as they are.

## Limits

- The simulation has no real frontend, moving objects, vegetation, sloping ground or glass, and its odometry drifts at a
  constant rate per drive.
- The recordings are one city centre and one sensor. Their loops are not surveyed (good to 0.1 to 0.3 m), and they are
  the ones the annotators chose. The way between the two ends is left out, so whole runs are still to be tried.
- Views that share nothing cannot be closed by any rule on the two clouds.
- The clouds must have the sensor at their origin, one view per submap, or the free space is wrong.
- It takes longer: a median of 11 s against 5 s per junction drive of about 60 submaps, and 32 s against 4 s in the
  control, with four drives run at a time on 4 cores.
- The ROS 2 node has the parameter, but it was not built or run there for this note.

## Reproduce

```bash
cd tools/low_overlap_loop_bench   # needs the lidarslam package, open3d, small_gicp, kiss_matcher
python run.py --families crossing backside --seeds 100-114 --keep-poses poses --out a.jsonl
python run.py --families aisles aisles_long retrace --seeds 100-107 --out b.jsonl
python run.py --families opposite --seeds 100-102 --out c.jsonl
python summary.py a.jsonl b.jsonl c.jsonl --poses poses --figures figures
python run.py --families aisles_long --seeds 200-207 --out d.jsonl \
    --methods none lidar_slam lidar_slam_open new new_prune
python without_gates.py --families crossing backside --seeds 100-114 > without_gates.jsonl
# Real: one directory per unpacked recording. About 1.5 minutes per drive with four at a time; 16 GB of memory.
python real.py 0014 0022 0011 --out loops.jsonl
python real.py 0014 0022 0011 --elsewhere --out elsewhere.jsonl
python real_summary.py loops.jsonl elsewhere.jsonl --thresholds thresholds.json
```

The results are in `bench_report/data/low_overlap_loops_2026-12-29`.
