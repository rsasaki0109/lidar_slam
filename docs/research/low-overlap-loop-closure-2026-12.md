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
- **On whole real recordings it is not better than LIO-SAM's rule** ([below](#whole-recordings)). Over five, 5 to 7 km each,
  it closes 60 of 73 loops the odometry leaves open, LIO-SAM's rule 54 with a retuned and 52 with its published
  limit, and this repository's present search 19. One recording came out worse than the odometry alone, because of wrong
  loops. Of the three criteria set beforehand one is met.
- **No street settings of the low-overlap rule can be recommended without checking the result.** The set this note first
  recommended was run as a whole afterwards ([below](#the-recommended-settings-together)): 56 of 73, and one recording
  worse than its odometry.
- **On five fresh recordings LIO-SAM's rule does better** ([below](#five-fresh-recordings)). It closes 72 of 94 loops with
  no wrong one, the street settings 67 with 12 wrong ones, and its ATE is the smaller in 4 of 5. Over all ten the two
  close the same number (124 and 123 of 167), with 0 and 20 clearly wrong edges.
- **The two rules are good at different loops** ([below](#split-by-overlap), split after the results were seen). Of the
  loops that share less than half of the view the street settings close 42 of 56 and LIO-SAM's rule 23; of the others 81
  and 101 of 111. Using them together closes more loops, 146, but the trajectory is worse than with LIO-SAM's rule alone
  in 7 of 10 recordings, so it was dropped ([below](#tried-and-dropped-both-rules-together)).
- **LIO-SAM's rule is now an option of the backend**, `keyframe_icp_loop_closure`, and closes the same 124 of 167 there with
  no clearly wrong edge ([below](#lio-sams-rule-in-the-backend)).
  **On five unused recordings it closes 95 of 120**, the present search as set for a car 78, both without a clearly wrong
  edge. It can be recommended for long recordings on foot in streets ([below](#the-option-on-five-unused-recordings)).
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
[written down](https://github.com/rsasaki0109/lidar_slam/blob/develop/bench_report/data/low_overlap_loops_2026-12-29/plan.txt)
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

## Real recordings, short drives

["Annotated ground truth for LiDAR SLAM loop closures"](https://zenodo.org/records/18527593) (CC BY 4.0): a handheld
MID-360 in a city centre, with loops aligned by hand and refined by ICP. Many join the two sides of a wide street.
Every annotated loop becomes a short drive (`real.py`): 15 s of walking at either end, the later end off by the drift the
recording's own odometry gathered since the annotated loop before it. In a second drive the later end is a place at
least 100 m away ("elsewhere"), so that any loop is wrong.

The [plan](https://github.com/rsasaki0109/lidar_slam/blob/develop/bench_report/data/low_overlap_loops_2026-12-29/plan_real.txt)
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
- **These drives understate LIO-SAM's rule.** It aligns a scan to the 51 submaps around the old place, some 75 m of
  walking, and here only 15 s of it are there. On the whole recordings its fitness is far smaller and its published limit
  works well.
- Loops with much drift are few: 7 of the 24 start off by 0.5 m or more. Of these the default limits close 5, the street
  limits 5 (one wrong), the retuned present search 3 (one wrong). In the others an alignment that hardly moves is right.

## Whole recordings

`whole.py` puts the recording's own odometry in from start to end. For every method the graph is optimized after each
loop, and the next places are looked for at the corrected poses, within 60 m. The odometry's error reaches 27 to 110 m
against the annotators' trajectory. The
[plan](https://github.com/rsasaki0109/lidar_slam/blob/develop/bench_report/data/low_overlap_loops_2026-12-29/plan_whole.txt)
was committed after 0013 (development) and before the others; 0016 and 0019 had not been used at all.

A loop is closed if the two ends of the annotated loop are within 0.5 m and 5° in the final trajectory. Counted are the
73 of 97 that the odometry alone leaves open. A loop edge is clearly wrong if more than 2 m or 5° off, judged near
annotated loops only.

| | closed (of 73) | clearly wrong edges | ATE 0011 | 0014 | 0016 | 0019 | 0022 |
|---|---|---|---|---|---|---|---|
| odometry alone | 0 | | 8.4 | 5.5 | 4.4 | 23.0 | 6.0 |
| low overlap, default limits | 44 | 0 of 120 | 8.5 | 1.4 | 4.5 | 23.6 | 0.9 |
| **low overlap, limits for streets** | 60 | 7 of 205 | 8.5 | 1.2 | 1.6 | 1.0 | **20.5** |
| the same + `loop_prune_inconsistent` | **64** | 5 of 207 | 8.5 | 1.0 | 1.6 | 1.6 | 0.8 |
| present search | 19 | 1 of 28 | 8.4 | 5.1 | 4.4 | 23.0 | 6.0 |
| present search, limit from 0013 | 35 | 12 of 144 | 8.5 | 6.7 | 2.0 | 23.4 | 3.5 |
| LIO-SAM's rule | 52 | **0 of 102** | 8.1 | 1.1 | 4.4 | 0.9 | 0.3 |
| LIO-SAM's rule, limit from 0013 | 54 | 2 of 169 | 9.8 | 0.4 | 4.2 | 1.9 | 0.9 |
| KISS-Matcher, no overlap gate | 33 | 3 of 66 | 5.6 | 0.5 | 4.4 | 5.8 | 0.3 |

ATE in metres, between the first and the last annotated loop.

![Trajectories of two recordings per method, against the annotators'](../assets/images/low_overlap_loops_whole.png)

Judged for the street limits without pruning, as the plan says:

1. At least 1.5 times as many loops as the best other method: **not met**, 60 against 54.
2. At most 5 % clearly wrong edges: met, 3.4 %.
3. A smaller ATE than that method (LIO-SAM's rule, limit from 0013) in at least 4 of 5: **not met**, 3 of 5.

- Two wrong loops bend 0022 from 6.0 to 20.5 m. In the run with the pruning
  both are gone. Over the five recordings 31 edges of the runs without it are, 27 of them good ones; one closed loop is
  lost and five are won. It is no safeguard, as the runs [below](#the-recommended-settings-together) show.
- The default limits accepted nothing clearly wrong, but in 0016 and 0019 they close hardly anything: a first loop that
  is refused leaves the drift to grow beyond the 8 m the search covers.
- No method closes the two outermost loops of 0011, where the odometry is 16 and 27 m off.
- Among the 17 open loops of 0014, 0022 and 0011 that share less than half of the view, the new search closes 14 (either
  limits) and LIO-SAM's rule 11 or 12. This split was made afterwards.

**The limits for streets are not for look-alike places.** On the simulated drives above they close wrong loops in 6 of 8
drives of equal aisles (default: 0) and 4 of 15 junctions (default: 0). The defaults stay as they are.

### The recommended settings together

The runs above look for loops at the corrected poses by way of `drop_covered_submaps`, set so that nothing is dropped.
The option made for that, `loop_search_from_optimized_poses`, came to `develop` meanwhile. This note recommended it with
the street limits and the pruning, without having run the three together. The
[expectations](https://github.com/rsasaki0109/lidar_slam/blob/develop/bench_report/data/low_overlap_loops_2026-12-29/plan_street.txt)
were written before these runs, but the recordings are the same five, so this is no fresh test.

| | closed (of 73) | clearly wrong edges | ATE 0011 | 0014 | 0016 | 0019 | 0022 |
|---|---|---|---|---|---|---|---|
| odometry alone | 0 | | 8.4 | 5.5 | 4.4 | 23.0 | 6.0 |
| street limits, pruning, as above | 64 | 5 of 207 | 8.5 | 1.0 | 1.6 | 1.6 | 0.8 |
| **the recommended settings** | 56 | 8 of 186 | 8.0 | **6.4** | 0.7 | 1.5 | 2.5 |
| present search as set for a car | 28 | 0 of 31 | 8.4 | 3.7 | 4.4 | 22.9 | 0.4 |

1. At least 60 loops closed: **not met**, 56.
2. At most 5 % clearly wrong edges: met, 4.3 %.
3. No ATE more than 10 % above the odometry's: **not met**, 0014 is 18 % above.

**So the recommendation is withdrawn.** The acceptance rule and its limits are the same in both rows; only the poses the
searches start from differ slightly. In 0014 the first loops came out better than before (three right ones, where the
earlier run had two that are 4 and 6 m off). Then one loop 20 m off was accepted, and seven annotated loops the
earlier run closed end up 9 to 24 m apart, farther than the 8 m the search covers. In 0022 four wrong loops, each 3 to
4 m off, agree with each other, so the pruning keeps them. One accepted loop decides much of a recording, and
the 64 above is as much one draw as the 56 here.

The last row is a fairer rival than "present search" above: the loop search of `lidarslam_urbannav_hk.yaml`, with coarse
alignment, 3 m GICP correspondences, a fitness limit of 1.0, and the correction limited where the robot is instead of
at the map origin. The limit at the origin is the default and can refuse right loops far away from it. It closes half as
many loops as the recommended settings, but accepts nothing clearly wrong and is never worse than the odometry. The new
search has the smaller ATE in 3 of 5; 4 were asked for to call it better.

### Tried and dropped: following only confirmed loops

One wrong loop moves the poses every later search starts from. So a new loop was made to move them only once another loop
agreed with it: out over one, along the odometry and back over the other had to end within 0.5 m + 2 % of the odometry
travelled and 3°. An unconfirmed loop still counted in the final graph. Tried with the street settings on 0013 and 12
simulated drives only (aisles and junctions, seeds 300 to 305), with the condition for going on
[written down before the second form](https://github.com/rsasaki0109/lidar_slam/blob/develop/bench_report/data/low_overlap_loops_2026-12-29/plan_confirmed.txt).

| | 0013, closed (of 12) | clearly wrong edges | simulated drives with more wrong loops |
|---|---|---|---|
| without | 11 | 1 of 33 | |
| loops compared up to 75 m of odometry apart | 11 | 0 of 25 | 1 of 12 |
| up to 150 m apart | 10 | 3 of 35 | 1 of 12 |

It holds back right loops as well as wrong ones. The first right loop after a long way has no partner yet, so the drift
stays, and the next search starts from the wrong place: in the simulated drive it then took the neighbouring aisle, twice,
and those two agreed with each other. Up to 75 m two right loops of 0013, about 100 m apart, could not confirm each other,
and the loops after them were missed. The option was removed without using the five recordings set aside for judging it.

### Five fresh recordings

The next idea against the same weakness held nothing back: with `loop_search_without_latest: 2` every query was searched
from the latest optimized poses and also from the poses without one of the two latest loops, and the loop with the
most shared surface was taken. On 0013 with a wrong loop planted it closed 5 of 5 loops instead of 0, so it went on to
recordings 0002, 0003, 0009, 0017 and 0021, unused until then. The
[criteria](https://github.com/rsasaki0109/lidar_slam/blob/develop/bench_report/data/low_overlap_loops_2026-12-29/plan_two_starts.txt)
were committed before the download. This is also the first fresh test of the street settings.

| | closed (of 94) | clearly wrong edges | ATE 0002 | 0003 | 0009 | 0017 | 0021 |
|---|---|---|---|---|---|---|---|
| odometry alone | 0 | | 15.0 | 3.9 | 5.3 | 10.0 | 6.1 |
| **LIO-SAM's rule** | **72** | **0 of 183** | 1.0 | 0.4 | 4.4 | 7.2 | 1.4 |
| present search as set for a car | 52 | 0 of 81 | 12.3 | 0.5 | 5.8 | 7.2 | 2.4 |
| street settings | 67 | 12 of 310 | 4.7 | 0.5 | 0.8 | 8.4 | 2.5 |
| street settings, second starting place | 70 | 9 of 316 | 12.5 | 1.1 | 1.0 | 6.8 | 3.2 |

- **LIO-SAM's published rule is the one to beat here, and neither form beats it.** Its ATE is smaller than the street
  settings' in 4 of 5. The exception is 0009: 3 of its 12 open loops against 12.
- The second starting place met the two conditions for keeping it, the first one barely (three loops more in all, two
  fewer in 0009). It missed the 80 % asked for to recommend it, and both comparisons with other methods.
- Against the street settings alone its ATE is larger in 4 of 5, for 1.8 times the run time. No condition had been set on
  that. Three loops more is no more than one accepted loop can change. **So the option was removed**; it is in commit
  `e165d29`.
- The street settings made no recording worse than its odometry this time.

One annotated loop of 0021 was left out for every method: the car stood still there, and that chunk has no submap.

### Split by overlap

The open loops of all ten evaluation recordings, by the share of the later view that the earlier one has within 0.3 m
(`whole_overlap.py`, measured as for the short drives). **The split was made after the results were seen, so it is a lead
and not a test.** Closed in the final trajectory:

| overlap | loops | street settings | LIO-SAM's rule | present search as set for a car |
|---|---|---|---|---|
| below 0.3 | 16 | **8** | 2 | 0 |
| 0.3 to 0.5 | 40 | **34** | 21 | 12 |
| 0.5 and more | 111 | 81 | **101** | 68 |

- Both halves of the recordings show it: below 0.5 it is 24 against 15 of 32 in the first five and 18 against 8 of 24 in
  the fresh five; from 0.5 on 32 against 37 of 41, and 49 against 64 of 70.
- Most annotated loops share much of the view, so the totals above are decided there.
- A few recordings carry much of it. Of the 24 low-overlap loops only the street settings close, 14 are in 0009 and 0016.
  Of the 27 others only LIO-SAM's rule closes, 15 are in 0002. Loops of one recording are not independent: one closed
  loop brings the next within reach, and one wrong loop puts them out of it.
- 17 of the 20 clearly wrong edges of the street settings lie near loops that share half of the view or more.

### Tried and dropped: both rules together

The split suggests asking LIO-SAM's rule first and the low-overlap rule, with the street limits, only where the first finds
nothing. This was tried in the benchmark tool only (`whole.py`, methods `both` and `both_checked`), on the ten recordings
used already. `both_checked` also takes out a low-overlap loop that the graph leaves open once LIO-SAM's rule has added one.
The three conditions for going on to unused recordings were written down first (`plan_both_rules.txt`):

| condition | LIO-SAM's rule | `both` | `both_checked` |
|---|---|---|---|
| closes at least 137 of the 167 open loops | 124 | 145 | 146 |
| at most 2 % of the judged edges clearly wrong | 0 of 285 | **15 of 566 (2.7 %)** | **12 of 557 (2.2 %)** |
| ATE clearly worse than LIO-SAM's rule in at most 2 of ten | | **7** | **7** |

- It closes more loops, but the trajectory gets worse: the ATE goes from 1.0 to 4.7 m in 0002 and from 1.4 to 6.7 m in
  0021 (`both_checked`). It is clearly better in one recording, 0017 (7.2 to 6.2 m).
- Every clearly wrong edge comes from the low-overlap rule. The check took out few of them.
- On 0013, LIO-SAM's rule accepts nothing, so this is the low-overlap rule alone: 4 of 12 loops when the search starts at
  submap 0 and 7 of 12 when it starts at 1, 2 or 3. The backend with the same limits closes 11; the reason was not found.
  A few loops more or less in one run say little.

### LIO-SAM's rule in the backend

`keyframe_icp_loop_closure` (off by default) is LIO-SAM's published rule as an option of `graph_based_slam`: the newest submap
against the 25 submaps on each side of the nearest candidate, point-to-point ICP, accepted at a mean squared distance of at
most `keyframe_icp_max_fitness` (0.3 m²). It is written anew and works on the whole clouds, not on LIO-SAM's features.
The [checks](https://github.com/rsasaki0109/lidar_slam/blob/develop/bench_report/data/low_overlap_loops_2026-12-29/plan_keyframe_icp.txt)
against the benchmark tool were written down first, and both are met:

| | benchmark tool | backend |
|---|---|---|
| accepted in 240 queries with the same clouds | 45 | the same 45, at most 0.3 mm apart |
| open loops closed in the ten recordings | 124 of 167 | 124 of 167 |
| clearly wrong edges | 0 of 285 | 0 of 280 |
| ATE lower than the other's (equal in one) | 1 of ten | 8 of ten |

- **This shows that the option is the same rule. It is no new test of the rule**: the recordings are the used ones.
- Use it with `loop_search_from_optimized_poses`, as here. The runs looked for loops within 60 m, after 130 m of travel.
- It can find nothing: no loop in 0016 (and none in 0013 with the tool). Where little of the view is shared it closes
  less than the low-overlap rule ([above](#split-by-overlap)).
- On plain walls the ICP stops early and can leave about 0.1 m, in the backend as in Open3D.

### The option on five unused recordings

The last five recordings (0004 to 0008, 120 open loops) had not been downloaded before the
[conditions](https://github.com/rsasaki0109/lidar_slam/blob/develop/bench_report/data/low_overlap_loops_2026-12-29/plan_keyframe_icp_evaluation.txt)
for recommending the option in streets were written down. It was compared with the present search as set for a car, one run
each. All four are met, two of them narrowly:

| condition | `keyframe_icp_loop_closure` | present search, set for a car |
|---|---|---|
| closes at least 1.2 times as many open loops | 95 of 120 (1.22 times; 94 needed) | 78 of 120 |
| at most 1 % of the judged edges clearly wrong | 0 of 170 | 0 of 90 |
| ATE in no recording clearly worse than the odometry alone | none | none |
| ATE clearly worse than the car settings in at most one | none | |

| ATE [m] | 0004 | 0005 | 0006 | 0007 | 0008 |
|---|---|---|---|---|---|
| odometry alone | 19.97 | 16.23 | 7.83 | 6.25 | 4.36 |
| present search, set for a car | 3.40 | 5.58 | **0.87** | **0.76** | 2.53 |
| `keyframe_icp_loop_closure` | **0.59** | **1.04** | 0.96 | 0.85 | **1.67** |

- "Clearly" is more than 10 % and 0.1 m. In 0006 and 0007 the option is 10 to 12 % worse, but by 0.09 m.
- So for long recordings on foot in streets the option can be recommended. The settings are in
  `ros/lidarslam/param/lidarslam_street_walking.yaml` ([how to use it](../getting-started.md)). That file, run as it is, gives
  the same five trajectories to the byte.
- The benchmark puts 0.3 s of points into a submap, the backend takes one scan, 0.1 s at 10 Hz. With 0.1 s the preset closes
  89 of the 120, with no clearly wrong edge in 159 and an ATE of 0.64, 0.77, 1.01, 0.81 and 2.04 m. The limit set beforehand
  was 86 ([plan](https://github.com/rsasaki0109/lidar_slam/blob/develop/bench_report/data/low_overlap_loops_2026-12-29/plan_street_preset.txt)).
- The loop edges are as firm as the odometry chain and the robust kernel hardly acts, so a wrong loop would bend the map.
  None was accepted here or in the ten recordings before; another place can differ.
- Same city and sensor as all others. Other sensors, a car's speed and indoor places were not tested.

## Limits

- The simulation has no real frontend, moving objects, vegetation, sloping ground or glass, and its odometry drifts at a
  constant rate per drive.
- The recordings are one city centre and one sensor. Their loops are not surveyed (good to 0.1 to 0.3 m), and they are
  the ones the annotators chose.
- By default the backend looks for loops at the odometry's poses, not the corrected ones, and would miss most of the loops
  of the whole recordings. `loop_search_from_optimized_poses` changes that.
- Every method ran once per recording. How far the numbers move with small changes was seen only for the street limits and
  on 0013.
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
# Whole recordings also need gtsam. 4 minutes to an hour per run.
python whole.py 0014 0022 0011 0016 0019 --cache clouds --keep-poses poses --out whole.jsonl
python whole_summary.py whole.jsonl
python whole.py 0002 0003 0009 0017 0021 --methods none icp_lio_sam lidar_slam_car street \
    --cache clouds --out fresh.jsonl   # about 3 hours with four at a time
python whole_overlap.py 0014 0022 0011 0016 0019 0002 0003 0009 0017 0021 --cache clouds --results whole.jsonl fresh.jsonl
python whole.py 0014 0022 0011 0016 0019 0002 0003 0009 0017 0021 --methods both both_checked \
    --cache clouds --out both.jsonl   # about 2.5 hours; needs low_overlap_module.cpp built
python whole.py 0014 0022 0011 0016 0019 0002 0003 0009 0017 0021 --methods keyframe_icp \
    --cache clouds --out keyframe_icp.jsonl   # about 25 minutes
python whole.py 0004 0005 0006 0007 0008 --methods none keyframe_icp lidar_slam_car \
    --cache clouds --out unused.jsonl   # about 40 minutes; 20 GB of free disk space
```

The results are in `bench_report/data/low_overlap_loops_2026-12-29`.
