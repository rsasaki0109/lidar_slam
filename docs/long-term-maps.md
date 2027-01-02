# Keep One Map Over Time

A long-term map store keeps the mapping sessions of one place. Each new session finds itself in
the stored map without an initial pose, is added to it, and can remove what has gone. The store
exports one Autoware map bundle (`pointcloud_map/`, `map_projector_info.yaml`) from all its
sessions. It runs without ROS 2, with the Python wheel of v0.14.0 or later
([how to install it](https://github.com/rsasaki0109/lidar_slam#without-ros-2-pip-preview); PyPI has only v0.12.0).

The store is experimental. The results below are from NCLT (one campus, 20 sessions over
fourteen months); the [long-term mapping plan](roadmap/long-term-mapping-2026-11.md) has every
check and its preregistered rule.

## Start a store

The first session creates the store:

```bash
python -m lidarslam live first.bag --out run1 --store STORE \
  --odometry-params ODOMETRY.yaml --backend-params BACKEND.yaml
```

`live` plays the log as a live session and adds the session to `STORE` when it finishes.

The map takes its frame from this session, with the tilt its odometry started with. A recording that starts while the sensor
moves was typically 2 to 9 degrees off the vertical, and 5 degrees are 9 m of height over 100 m. `--level` (experimental, off by
default) finds the vertical from the accelerometer over the whole session and turns the session to it before it
starts the store. It does nothing for later sessions, nor for a store that exists. On seven Oxford Spires sessions not used to develop it,
0.6 to 11.6 degrees became 0.02 to 0.17. On 29 NCLT sessions the median fell from 4.6 to 0.6, but two stayed 1.7 and 1.9 off and
it is not clear how level the ground truth is there, so it missed the limit set for turning it on by default
([the check](roadmap/long-term-mapping-2026-11.md)). It needs at least a minute of data and a right IMU mounting, and is not used with GNSS;
`store_level` in the summary says what was done. Start standing still where you can.

## Add a session

```bash
python -m lidarslam live later.bag --out run2 --store STORE \
  --odometry-params ODOMETRY.yaml --backend-params BACKEND.yaml \
  --relocalize-anywhere --detect-changes
```

- `--relocalize-anywhere` searches the whole store for where the session is, for as long as it
  runs, so the session can start anywhere. `--start-near-first-submap` (search within 5 m of the
  first stored submap) and `--initial-pose` are the alternatives when the start is known.
- `--detect-changes` traces the session's scans through the stored map and removes old points
  it sees through. `--refine-visibility` also holds back new points seen only briefly. It is the
  recommended mode for a single update ([Review Map Updates](map-review.md)); on a store of 20
  sessions it held back structure the store confirms, and the persistent layer (below) is the
  way to leave out what does not last.

A session that never anchors is still committed, in its own frame, but it is not part of the map:
the export leaves it out and says so, and the review, displacement and navigation grid tools do
not see it.
Later sessions are added as usual. To drop it, `store rollback` while it is the latest.

## Heights are fitted to the store

Odometry drifts in height, and an anchor transform fitted at the start can leave a session tilted
or offset by a metre or more further on. Before an anchored session is committed, `live`
compares its heights with the stored sessions in two ways: its submap positions where the paths
overlap (within 1.5 m), and the ground each submap saw with the stored ground under it (the
lowest points of each 1 m column, against the stored ground point, taken the same way, nearest
in height within 0.3 m across; a submap needs 50 of them). The ground comparison also works
where the session drives other streets than the store but sees the same ground. Then, by
default, it:

1. fits a roll, pitch and height offset to the session (`--no-tilt-correction` turns it off);
2. fits a height offset along the session, every 30 submaps (`--no-height-profile` turns it off);
3. refuses the session if the remaining height difference is above 1.5 m at the 95th
   percentile (`--max-height-drift M`; `0` turns the check off). A refused session stays
   uncommitted.

Where the session leaves the stored map, the height offset can rest on submaps that share less
than 10% of their ground with it. Such readings catch real drift, but some are a metre off, and
the offset is held along the stretch beyond them. If that moves a stretch by more than 0.2 m,
`live` warns:

```
[WARN] store: session 0003: submaps 183-282 were raised by up to 1.21 m on little shared ground; their height is not verified
```

The stretches are also in the summary and in the session's entry in `store.json`
(`store_height_profile.unverified_stretches`). The map is not changed by the warning: compare the
heights there with another source, or roll the session back (`store rollback`, while it is the
latest) and add it again with `--no-height-profile`. Of 27 updates scored against ground truth, 6
were reported; the reported stretches were 0.2-1.3 m off (vertical RMSE), in four of the six less
than without the offset.

The warning asks for a look; it does not say which way the offset went. On Oxford Spires Keble 05 it
made a correct stretch worse (vertical RMSE 0.05 to 0.70 m):

![Oxford Spires Keble 05: the height profile lifts a stretch off the map by up to 1.2 m](assets/images/long_term_unverified_height_keble.gif)

On NCLT 2012-05-26 the same warning covers a stretch it brought closer to the truth (0.55 to 0.22 m):

![NCLT 2012-05-26: the height profile brings a stretch off the map closer to its true height](assets/images/long_term_unverified_height_nclt.gif)

(MP4: [Keble 05](assets/images/long_term_unverified_height_keble.mp4),
[NCLT](assets/images/long_term_unverified_height_nclt.mp4), 1280x720; made with
`bench_report/data/long_term_2026-11/oxford/render_unverified_heights.py`)

Each step needs at least 20 compared submaps, so a session that shares little with the store is
added at its anchor transform, unchecked. The change evidence is traced where the session is
finally placed, after these corrections.

Comparing paths alone, six NCLT update sessions (the pairs in "Should this session update the
map?") overlapped the stored path in 0-2 submaps and went in uncorrected, one 3.35 m off. With
the ground, 153-468 submaps of each were compared and all six were corrected. Their height
error against the dataset's ground truth (90th percentile) went from 3.93 to 0.66 m, 2.52 to
0.87 m, 2.39 to 0.77 m, 1.86 to 1.01 m and 0.72 to 0.46 m; 0.64 m stayed 0.68 m. The error
includes that of the base session against the ground truth (0.5-0.9 m).

The stored side of the ground comparison is the stored ground, not every stored point: against
every point, ground a session put metres off found walls and trees at its height and looked
level. On the 20-session NCLT chain below, that fitted 2012-03-31 to the wrong tilt (roll
-0.25°, pitch 1.0°, against 1.0° and 1.75° comparing paths alone) and let it in 6.2 m off at
the 90th percentile; the 2012-11-16 → 11-17 pair stayed 4.0 m off.

On NCLT, the corrections brought the height consistency of the 20-session store to 0.11 m (the
median over sessions of the 95th percentile of the height difference of their paths) comparing
paths alone, and 0.13 m with the ground. The ground pulls the paths a little apart and the
sessions closer to the truth: rebuilt with the same 19 updates, the store's height error against
the ground truth (median over sessions of the 90th percentile) went from 0.86 to 0.78 m, its
worst session from 2.10 to 1.98 m, and the share of 20 m cells whose ground is more than 0.3 m
off the other sessions' from 3.8% to 2.8%. All 19 updates were committed either way. On
sessions the chain had not used, the paths-only corrections cut the median from 0.21 m (tilt
only) to 0.11 m. Tracing the change evidence
after the corrections cut the removed voxels that a later session still sees from 22% to 17%.

## Several robots

Robots can update one store at the same time: every change of `store.json` holds a lock
(`store.lock`) and reads the list again first, so no commit is lost. Each robot localizes in,
fits its heights to and traces its changes through the sessions committed when it started, not
those of the robots running beside it; a session committed meanwhile is recorded in its entry
as `concurrent_with`. On NCLT, three robots added at once matched, within 0.002 m of height
consistency, the same three added one after another. The lock is a POSIX `flock` on the store
directory, so the robots must share one file system (not a network share without locking).

Robots on their own computers share a store through a map server:

![Three robots sharing a store through the map server](assets/images/long_term_map_server_robots.gif)

```bash
python -m lidarslam serve STORE --host 0.0.0.0 --port 8770      # on the server

python -m lidarslam live robot.bag --out run --store MIRROR \
  --map-server http://SERVER:8770 \
  --odometry-params ODOMETRY.yaml --backend-params BACKEND.yaml \
  --relocalize-anywhere --detect-changes                          # on each robot
```

Each robot pulls the committed sessions it lacks into its mirror, maps the session against
them, and pushes it back; the server commits it (with `concurrent_with`) and rebuilds the
bundle. `GET /map/cells?x=&y=&r=` lists the bundle's 20 m cells around a position and
`GET /map/pointcloud_map/<cell>.pcd` fetches one. The server has no authentication: serve it on
a trusted network. On NCLT, three robots through the server committed sessions byte-identical to
the same three sharing a store directory.

## Measure how far surfaces moved (experimental)

![What moved in fourteen months on NCLT](assets/images/long_term_displacement_nclt.gif)

([MP4](assets/images/long_term_displacement_nclt.mp4), 1120x630)

```bash
python -m lidarslam store displacement STORE --from 0003 --to 0017 --out displacement
```

Measures how far the surfaces of one session moved by another, along the surface normal (M3C2),
after re-aligning the later session tile by tile (ICP). It writes `displacement.pcd` (each core
point with its displacement, level of detection and whether it is significant),
`summary.json`, and `cells.csv` (fill and cut volumes per 5 m cell, from upward-facing
surfaces). Foliage is left out.

Read `median_lod_m` in `summary.json` first: a displacement is significant only above its level
of detection, which depends on how well the two sessions were mapped. On NCLT it was 0.05-0.12 m
for most pairs of sessions and about 0.23 m with a session that had drifted; moved patches were
recovered to within 0.03 m in most cases. A movement that covers a whole 30 m tile is taken as
misalignment and removed.

The volumes count significant displacements only (small holes in a surface are filled from
their neighbours). On NCLT, ground raised or lowered by four to nine times the run's level of
detection came out 5-16% short of its true volume; by one to three times it, 18-49% short. Read
them for changes several times the level of detection, as a lower bound for smaller ones.

On slopes the volumes use the vertical change, not the change along the normal. Heaps and pits
injected into two NCLT pairs came out 0-13% short; on a simulated construction site a pit's volume
came out at 94% of the true one and a heap's at 90%. Sides steeper than 37 degrees are left out or
take their neighbours' mean, so a pit with steep walls comes out short.
Where open ground fixes no sideways movement, the re-alignment makes none.

For such pits and heaps add `--steep-sides`: next to a change, the heights of both sessions are
compared directly where the sides are too steep. On a simulated site it was not developed on, a
pit with walls up to about 60 degrees went from 71% to 100% of its true volume and a heap from 86%
to 93%. It is off by default because it failed its acceptance test by one condition: on two of
four NCLT pairs it added 5.2% to the cut, where 5% was allowed, and whether that cut is real is not known
([measurements](roadmap/long-term-mapping-2026-11.md#volumes-on-sides-too-steep-for-a-core-preregistered-2026-12-31-before-the-runs)).
What the robot did not see, such as the floor of a narrow pit passed at a distance, is missing
either way: drive close to it.

## A map of what lasts (experimental)

```bash
python -m lidarslam store export STORE --layer persistent --out DIR
```

The normal export (`--layer live`) is the place as the latest session that looked left it, with the
cars parked that day. The persistent layer asks every session instead. For each 0.15 m voxel a
session votes *occupied* (it has a point within 0.3 m), *free* (its rays passed through) or not at
all (it did not look). A voxel with at least two votes stays when 70% or more of them are
occupied; one that a single session voted on stays, as nothing speaks against it. The store and its
live export do not change.

On NCLT, nine sessions each judged the map of the sessions before them. The share of the map they
saw through as gone was 26% lower in the persistent layer (median; 8% to 42%), and it kept 97% of
what they saw standing (at least 96%). So it takes out about a quarter of what is gone, not all of
it ([the check](roadmap/long-term-mapping-2026-11.md)). On Oxford Spires (handheld, sessions hours or two
days apart) six sessions judged it the same way: 50% lower (8% to 81%), with 99.9% kept.

- A new wall is left out until 70% of the votes on it are occupied; use the live map for what is
  there now.
- Sessions added without `--detect-changes` have no free votes on earlier sessions. Sessions added
  with `drop_covered` or `drop_stored` save only part of theirs; the layer was not checked on
  such stores.
- Whether a robot localizes better on it has not been checked.
- It counts the votes anew each time: 14 minutes and 6.2 GB for 21 sessions on 4 cores. At most
  the latest 64 sessions vote.

## Inspect, export, undo

```bash
python -m lidarslam store info STORE         # the committed sessions
python -m lidarslam store export STORE       # the Autoware bundle in STORE/export
python -m lidarslam store export STORE --before ID --out DIR  # the map before session ID
python -m lidarslam store rollback STORE     # take the latest session off the map
```

Sessions are append-only; a rollback leaves the session's files in place. What a session changed
can be reviewed and edited, by a person or an agent, before it is used:
[Review Map Updates](map-review.md).

## Should this session update the map? (experimental)

```bash
python -m lidarslam store assess STORE --out assess    # the latest session; --session ID for another
```

Compares a committed session with the map as it was before it, per 20 m floor cell
(`--cell-m`), in the 0.15 m voxels of the change evidence: what the session saw again
(within 0.3 m of the old map), what it added, and what its change evidence removed. A new voxel
counts as added only where the earlier sessions saw free space: their stored scans, traced from
their submap origins, passed through it and did not hit it (the removal rule of the change
evidence, the other way round). New structure where the map never looked (another viewpoint, a
longer range) is reported as "not seen before" and does not count. Likewise a removed voxel
does not count where the session saw a surface within 0.3 m of it ("shifted": the same wall or
ground a little off). Each cell is `keep`, `update` (at least 10% of what the session saw there
was added, or at least 10% of the old map there was removed, and at least 50 voxels),
`new_area` (the map had almost nothing there), `height_off` (the session's ground lies more
than 0.3 m above or below the map's there), `horizontal_off` (the session's structure, its points
more than 0.3 m above the ground, lies more than 0.5 m off the map's across: the shift a
translation-only NDT from where the session was placed finds onto the map's structure, as
normal distributions in 2 m and then 1 m cubes; a cell where the shift fits fewer than half its
points onto the map's surfaces, or fewer than as placed, is not judged across) or
`unseen` (the session saw too little of it to judge). The session gets one recommendation:

| Recommendation | When | Next |
| --- | --- | --- |
| `keep` | No new area, and fewer than 5% of the cells it saw changed | The map is current; `store rollback` keeps the map version unchanged |
| `update` | At least 5% of the cells changed, or some are new | Review them (`store candidates`, `store review-pack`), export, check the map for localization again |
| `remap` | More than half of the cells the session saw changed | Map the place again as a new store |
| `inspect` | Fewer than a quarter of the overlapping cells confirm half of what the session saw, and either fewer than 80% confirm 80% of what it saw where the map looked or, over those cells, the map confirms less than 90% of it; or a quarter or more of the cells with ground in both are `height_off`, or 30% or more of those with structure in both are off across by more than 1 m | The session does not fit the map (anchor, height fit, drift): roll it back and look at it |

`assess` writes `report.md` (the recommendation and the cells to update), `summary.json` and
`cells.csv` to `--out`. Without change evidence (a session added without `--detect-changes`)
removals are not assessed and the report says so.

The report also notes when a session **may have drifted slowly**: at least 30% of the cells with structure in both lie more than
0.5 m off across, and more than 2.5 times what the sessions of the map usually lie off each other. The recommendation stays as it
is, because well placed sessions show this at times, too. Look at the walls in the `horizontal_off` cells of the report, and take the session off
with `store rollback` if they are doubled. On 34 sessions not used to set it, the limit was passed by all of them when given a drift of up to
3 m, by one that really was 1.9 m off, and by three others ([the check](roadmap/long-term-mapping-2026-11.md)).

On NCLT (each update session starts from the dataset's ground truth, then `live
--detect-changes --refine-visibility --assess-update`), and on the same stores with the update
moved by 1 m and 3°. "Paths only" is `live` comparing heights where the paths overlap, as before
the ground comparison; the height error is the update's against the ground truth (90th
percentile) and across (median, with the ground), which `assess` does not see:

| Pair | Apart | Paths only: recommendation | Cells `update` / `height_off` / `horizontal_off` / new | Height error | With the ground: recommendation | Cells `update` / `height_off` / `horizontal_off` / new | Height error | Error across | Moved by 1 m, 3° / raised 1 m, 1° |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| 2012-11-16 → 11-17 | 1 day | `inspect` (height) | 0 / 15 / 10 / 15 | 3.9 m | `update` | 3 / 9 / 12 / 14 | 0.7 m | 0.55 m | `inspect` / `inspect` |
| 2012-11-04 → 11-16 | 12 days | `inspect` (across) | 4 / 9 / 16 / 9 | 0.6 m | `inspect` (across) | 0 / 3 / 30 / 9 | 0.7 m | 1.62 m | `inspect` / `inspect` |
| 2012-05-11 → 05-26 | 15 days | `inspect` (height) | 3 / 33 / 0 / 1 | 2.4 m | `update` | 4 / 7 / 0 / 1 | 0.8 m | 0.59 m | `inspect` / `inspect` |
| 2012-02-18 → 06-15 | 4 months | `inspect` (height) | 3 / 52 / 0 / 5 | 2.5 m | `update` | 4 / 7 / 4 / 5 | 0.9 m | 0.28 m | `inspect` / `inspect` |
| 2012-01-15 → 06-15 | 5 months | `update` (new area only) | 0 / 1 / 2 / 24 | 0.7 m | `update` | 0 / 1 / 2 / 24 | 0.5 m | 0.29 m | `inspect` / `inspect` |
| 2012-01-15 → 11-16 | 10 months | `inspect` (height) | 1 / 20 / 7 / 22 | 1.9 m | `inspect` (across) | 5 / 0 / 13 / 22 | 1.0 m | 1.13 m | `inspect` / `inspect` |

(The stores were moved after the session was committed: in the plane by 1 m and 3° about the
middle of its path, or raised by 1 m and tilted by 1°. Moved in the plane, the paths-only
stores were `inspect` too. The paths-only cells were counted with the earlier check across, a
nearest-point ICP.)

What this shows:

- **Most of what looked like change was height drift.** Comparing paths alone, the live height
  check did not run on these sessions (0-2 submaps of path overlap); 2012-02-18 → 06-15 went
  in 3.35 m off at the one it compared. Comparing the ground too, it corrected all six (see
  "Heights are fitted to the store"). Where the session is off in height, its change evidence
  removes the old ground and walls as seen through (the 15-day pair: 23% of the removed points
  had a new point within 0.15 m). `assess` compares the ground of every cell the two sessions
  share and called the four sessions with large height errors `inspect`; the two with small
  ones passed. After the ground correction none is off in height; the two that stay `inspect`
  are off across (next point).
- **Drift across is caught where most of the session still lands near the map.** In dense
  surroundings a session a metre off across keeps most of what it saw within 0.3 m of some
  surface of the map, so the fits pass it: the 12-day and 10-month pairs, 1.6 and 1.1 m off the
  ground truth across at the median, were `update` until `assess` also asked where the session's
  structure settles on the map's (a translation-only NDT per cell from where the session was
  placed, as a localizer would). They are off by more than 1 m in 58% and 34% of their cells
  with structure, the other four in 0-11%; the twelve moved sessions in 83-97%.
- **Where several sessions thickened the map, only distributions find the offset.** The check
  across was first a nearest-point ICP. On the 20-session store it found a fifth of the offset
  the ground truth gives cell by cell (2012-03-31: 0.2 m at the median against 0.8 m): with the
  stored walls 0.3-0.5 m thick from the sessions' disagreement, the session's points lie inside
  them and every nearest point is near. Aligned to the walls' normal distributions instead, the
  offsets follow the ground truth (slope 0.86, correlation 0.87-0.93 over the six pairs and 14
  sessions of the chain). Being true, they show that most sessions of the chain are more than
  0.5 m off the ones before in a third to a half of their cells (ground truth alike), so a cell
  is `horizontal_off` from half a metre (its changes there are the offset) but a session is
  `inspect` only when 30% of its cells are more than a metre off.
- **A misplaced session is caught.** All twelve moved sessions are `inspect`, those raised for
  their ground (a quarter to a half of the cells `height_off`). Moved in the plane, 9-19% of the
  cells where the session overlaps the map confirm half of what it saw, against 53-76% placed.
  Counting what the session saw anywhere alone called the winter-to-summer pair `inspect` for
  the leaves, so `assess` also asks where the map looked: over those cells the map confirms
  73-87% of what the moved sessions saw there, against 92-99% placed. Counting the cells with
  80% of it confirmed instead let three moved sessions through once their heights were fitted
  to the ground (72-89% of their cells, against 90-100% placed).
- **New viewpoints are not changes.** Comparing the maps alone (every new voxel away from the
  old map counted as added) called the one-day pair `remap`, with more additions than the
  ten-month pair. The same happened with the maps placed from ground truth, and at every voxel
  size and match distance tried (0.15-0.5 m, 0.3-2 m). With the visibility check 4% of those
  voxels count as added (9,013 of 204,329 one day apart).
- **How much changed is not checked.** NCLT has no labels of what changed. Treat the cells
  `update` lists as where to look. `keep` needs a session that changes fewer than 5% of the
  cells it sees and covers no new area; no pair here did.

`live` can do this at the end of a session. With `--assess-update` it writes the same report to
`OUT/update_assessment/` and the recommendation to its summary (`store_update`). With
`--rollback-unless-update` it also takes the session off the map again when the recommendation
is `keep` (the map version stays as it was) or `inspect` (the session does not fit). A `remap`
stays on the map for you to decide. The rollback is skipped when another robot committed a
session in the meantime, and a session taken off is not pushed to a map server.

```bash
python -m lidarslam live later.bag --out run2 --store STORE \
  --odometry-params ODOMETRY.yaml --backend-params BACKEND.yaml \
  --relocalize-anywhere --detect-changes --rollback-unless-update
```

## Is the update fit to localize on? (experimental)

After an `update`, check it with the localizer before using the map. Once a session is anchored
and committed, `live` writes `trajectory_committed.tum`: every live pose in the store frame as
the session went into the map (moved with the backend's optimized keyframes and the store's
height fits). `check_map_update.py` in lidar_localization_ros2 (its docs/map_check.md, "Check a map store
update") takes that run and the store, exports the map before the session (`store export --before`),
aligns the session's scans along that trajectory to the map before it and to the map with it
with the localizer's own registration, and says `adopt`, `review` or `reject`. With `--live` it
runs `live --assess-update` itself, so adding a session and checking it is one command, and
without `--out` it keeps its checks in the store (`localization_checks/`, which the store
ignores) to judge each session against how far the earlier ones were off.

The map before the session is the one that tells whether the session sits where it should: the
map with it holds its own scans along its own trajectory wherever it was placed. On six NCLT pairs
(lidar_localization_ros2's map_check.md has the table), the two updates that were more than a
metre off the ground truth horizontally (1.6 m and 1.1 m at the median) were off the map before
them at 54% and 35% of the places where it held their scans (`reject` and `review`), against
0-27% for the other four. `store assess` called all six `update` before it checked the offset
across, and calls those two `inspect` since. The same sessions moved by 1 m and 3° were off at
97-100%.

On the 20-session NCLT chain (with the ground), `store assess` called 5 of the 19 sessions
`update`, 13 `keep` and only 2012-03-31 `inspect`: still its worst in height (0.51 m at the 90th
percentile against the sessions before it), it was off in height in 29 of its 74 overlapping
cells. Across, it is off by more than a metre in 65% of the cells with structure, `inspect` on
its own too (with the nearest-point ICP it was 22%, under the threshold); the next sessions are
at 27% (2012-03-25) and at most 16%. The update check rejected it on its own too: off the map before it at 69% of the
places. It rejected no other session, and adopted none: a lifelong store's sessions disagree
among themselves by 0.3-0.5 m against the ground truth, about the check's 0.5 m offset, so the
other updates were off the map before them at 11-36% of the places and came out `review`.

## Repair a session that lies off the map (experimental)

```bash
python -m lidarslam store repair STORE    # the latest session
```

For a session that `store assess` calls `inspect` because it lies off the map across (more than 1 m in
30% of the cells with structure): it registers the session again against up to eight of the earlier
ones, in up to three rounds, and moves its submaps across and in heading; their heights and tilts stay. A round's result is taken only when the session's
structure then lies closer to the map, in the median and in the mean over the cells, because a
registration near a wrong place agrees with it. A session that is not off is left alone.

- The repaired session replaces the old one as a new session in one step. The old one's files stay
  in `sessions/`.
- **Its removals are dropped.** The change evidence was traced from the wrong place. The repaired
  session adds what it saw but takes nothing off the map; to get removals, take it off
  (`store rollback`) and add its log again.
- Only the latest session can be repaired, and not one stored with `drop_stored` (`lidarslam_lifelong`).
- It takes minutes: about 2 on a store of 3 sessions and 16 on one of 17 (NCLT, one core of a cloud
  machine).
- `still_off` in the output says that the result is still off: roll it back.

On two NCLT areas not used to build it, 12 sessions were given an error of 3 m in two ways, 23 cases of which were off:
odometry that turns away slowly, and one wrong turn at the start. 21 were repaired and none got worse. The median error
fell from 1.30 to 0.50 m (drifted) and from 1.84 to 0.46 m (turned); 20 ended within 1 m, the other was still
off and flagged as such. In most sessions about 0.15° of heading error was left. **Those errors were made, not recorded.** The one session
that really was off, on the store the method was built on, came from 1.23 to 0.45 m with an earlier version that did not
hold the heights. A session with no stretch within 1 m of its place cannot be repaired
([measurements](roadmap/long-term-mapping-2026-11.md)).

On Oxford Spires (handheld), where nothing was tuned, 9 of the 11 sessions called off were repaired, all to within
0.2 m where they share ground with the map (median 0.05 m turned, 0.13 m drifted). The other two shared too little structure.
None of the 10 sessions left as they were was called off.

Tracing the removals again from the repaired place was tried twice and is not done: more of them were wrong than
in a session that was placed well (18% and 23% against 12%).

## Limits

- **The offset across rests on structure.** A cell with fewer than 200 structure points (open
  ground, a car park) is not checked across, and a long plain wall pins the shift only across
  itself. The NDT starts where the session was placed and reaches a few metres through the 2 m
  cubes and their neighbours (on NCLT up to 4 m, as the ground truth): a session placed further
  off is caught by the fits instead (all six moved by 1 m and 3° fail them). The 1 m and 30% are
  set on NCLT: 2012-03-25 (27%) is close to them.

- **A session that drifts slowly can pass the check.** On Oxford Spires, five of eight sessions
  given a slow drift were not called off, with errors of 1.0 to 1.4 m across: too few of their
  cells were more than 1 m off. `store repair` leaves such a session alone.
  It happens without a made drift, too: NCLT 2012-11-16 is `keep` in a store of 20 sessions while 1.9 m off. The
  report notes a possible slow drift for these; a stricter recommendation would also have called off sessions that were well placed
  ([the check](roadmap/long-term-mapping-2026-11.md)).

- **The update check traces submaps, not scans.** Each earlier submap is traced from its
  origin, so a point the submap took from elsewhere in it can mark space free that was not; the
  removal rule (several separated views, almost no hit) keeps this rare, but the added counts
  are approximate.

- **The change evidence makes mistakes.** On NCLT, 17-19% of the removals a later session
  decided were kept by it. Most are removals decided closest to the rule, and some are real
  changes: an older session still sees what a newer one removed.
- **A brief overlap is neither corrected nor checked.** Below 20 compared submaps the height
  fits and the height check do not run. NCLT 2012-04-29 (14 submaps) needed no correction, but
  a session that drifts in a brief overlap goes in as it is.
- **Map-quality metrics do not show the corrections.** The corrected store's entropy is slightly
  lower and more of it is planar, but its plane patches are thicker on average, so the
  preregistered comparison was mixed.
- **A brief visit may not anchor.** `--relocalize-anywhere` anchors once two searches agree on
  a verified place. A session that is in the store only for a short while may not give them:
  on NCLT, 2012-04-29, which is in a new store for a few seconds and then for its last 20 s,
  did not anchor in real time, and 2012-02-12 anchored only at the end of its first 17 s visit.
  An odometry that starts tilted, as with a handheld sensor switched on while moving, makes the
  search slower: Oxford Spires Keble College 04 anchors only after a minute.
  The search itself is fast enough at the shipped Scan Context gate (the median search takes
  0.05-2.3 s per session in real time).
- **A second site.** On Oxford Spires (handheld), with stacked levels kept apart, the six Christ
  Church sessions went into one store with a height consistency of 0.11-0.16 m each; at the
  Bodleian Library the second session overlapped the first too little to be corrected and is
  0.4 m off in height ([the checks](roadmap/long-term-mapping-2026-11.md)).
- **Stacked levels.** Where the store has passed both under and over a place, the height check
  and fits compare with the nearest stored level (heights more than 2 m apart), so a session that
  drifts by about a floor height onto another level would be taken as on it. Comparing with the
  median of both levels had refused a session on the upper one (Oxford Spires, Christ Church 03).
