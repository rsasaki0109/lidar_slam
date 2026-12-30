"""The methods of run.py on real loops: a MID-360 carried through a city, with annotated loops.

Data: "Annotated ground truth for LiDAR SLAM loop closures" (CC BY 4.0),
https://zenodo.org/records/18527593, one unpacked directory per recording.

Every annotated loop becomes a short drive: the walk around its earlier place, a stand-in for the
way between, and the walk around its later place. The way between has the length that was walked
and no surfaces. The later place starts off by the drift the recording's own odometry gathered
since the last annotated loop before it, as if that one had been closed. The truth is the
recording's trajectory after its annotated loops (aligned by hand, refined by ICP) were closed.

With --elsewhere the later place is one that is not there at all: the walk around the place of
another loop, at least 100 m away. Every loop is then a wrong one.

  python real.py DIR... --methods none new lidar_slam --out results.jsonl
"""

from __future__ import annotations

import argparse
from concurrent.futures import as_completed, ProcessPoolExecutor
import json
import multiprocessing
import sys
import tempfile
import time
from pathlib import Path
from types import SimpleNamespace

import numpy as np

import run
import sim

RADIUS = 60.0      # m: the two sides of a street, plus the drift
SPACING = 1.5      # m between submaps
SLICE = 0.3        # s of points per submap, about 0.4 m of walking
STEP = 80.0        # m, see make_drive
AROUND = 1         # chunks of 5 s before and after the annotated one
OVERRIDES = {'lidar_slam': {}, 'lidar_slam_open': {'threshold_loop_closure_score': 1e9},
             'new': {'low_overlap_loop_closure': True},
             'new_outdoor': {'low_overlap_loop_closure': True, 'low_overlap_min_explained': 0.75,
                             'low_overlap_min_information_ratio': 0.03}}


def session(root):
    found = sorted(Path(root).glob('**/session-mlc.mjs'))
    assert found, f'no session-mlc.mjs below {root}'
    return found[0].parent


def read_poses(path):
    lines = path.read_text().split('\n')
    return np.array([[[float(v) for v in lines[1 + 5 * i + 1 + k].split()] for k in range(4)]
                     for i in range(int(lines[0]))])


def distance_walked(poses):
    return np.r_[0, np.cumsum(np.linalg.norm(np.diff(poses[:, :3, 3], axis=0), axis=1))]


def read_loops(folder, truth):
    """The annotated loops as (earlier, later) chunks, by the later one; not neighbours."""
    walked = distance_walked(truth)
    edges = json.loads((folder / 'session-mlc.mjs').read_text())['loop_closure_edges']
    pairs = {tuple(sorted((e['index_from'], e['index_to']))) for e in edges}
    return sorted((p for p in pairs if walked[p[1]] - walked[p[0]] >= run.MIN_TRAVEL),
                  key=lambda p: p[1])


def chunk_submaps(folder, chunk):
    """(pose in the chunk, points in the sensor frame) every SPACING along one chunk."""
    import laspy
    rows = np.loadtxt(folder / f'trajectory_lio_{chunk}.csv', skiprows=1)
    times, poses = rows[:, 0], np.tile(np.eye(4), (len(rows), 1, 1))
    poses[:, :3, :] = rows[:, 1:13].reshape(-1, 3, 4)
    cloud = laspy.read(folder / f'scan_lio_{chunk}.laz')
    points, stamps = np.asarray(cloud.xyz), np.asarray(cloud.gps_time)
    walked = distance_walked(poses)
    out = []
    for at in np.arange(0.5 * SPACING, max(walked[-1], SPACING), SPACING):
        k = min(int(np.searchsorted(walked, at)), len(times) - 1)
        part = points[np.abs(stamps - times[k]) < 0.5e9 * SLICE]
        if len(part) >= 500:
            out.append((poses[k], (part - poses[k][:3, 3]) @ poses[k][:3, :3]))
    return out


def make_drive(folder, loops, number, elsewhere=False):
    truth = read_poses(folder / 'session-mlc_poses.mrp')
    odometry = read_poses(folder / 'session_ini_poses.mri')
    walked = distance_walked(truth)
    first, second = loops[number]
    before = [b for _, b in loops if b < second]
    since = max([first, *before])
    start = truth[since] @ np.linalg.inv(odometry[since])  # odometry from there on
    shown = second
    if elsewhere:
        far = [k for pair in loops for k in pair
               if min(np.linalg.norm((truth[k] - truth[p])[:3, 3])
                      for p in (first, second)) > 100]
        if not far:
            return None
        shown = far[number % len(far)]
    drive = SimpleNamespace(truth=[], odometry=[], scans=[])

    def add(true, assumed, scan):
        # Where two chunks meet; the backend drops submaps closer than 1 m.
        if drive.odometry and np.linalg.norm((assumed - drive.odometry[-1])[:3, 3]) < 1.1:
            return
        drive.truth.append(true)
        drive.odometry.append(assumed)
        drive.scans.append(scan)
    for chunk in range(max(0, first - AROUND), first + AROUND + 1):
        for pose, scan in chunk_submaps(folder, chunk):
            add(truth[chunk] @ pose, truth[chunk] @ pose, scan)
    drive.earlier = len(drive.truth)
    # The way between, up in the air: beyond RADIUS of both places and, coming back another way
    # than going out, of itself; in steps the backend does not take for a jump (100 m).
    there, back = truth[first][:3, 3], (start @ odometry[second])[:3, 3]
    aside = (back - there) * [1, 1, 0]
    aside *= 0.5 * STEP / np.linalg.norm(aside)
    steps = max(1, int(np.ceil(0.5 * (walked[second] - walked[first]) / STEP)) - 1)
    out_way = [there - aside + [0, 0, k * STEP] for k in range(1, steps + 1)]
    home_way = [back + aside + [0, 0, k * STEP] for k in range(steps, 0, -1)]
    top = 0.5 * (out_way[-1] + home_way[0]) + [0, 0, 0.75 * STEP]
    ball = np.random.default_rng(0).normal(size=(2000, 3))
    ball *= 8.0 / np.linalg.norm(ball, axis=1, keepdims=True)
    for place in [*out_way, top, *home_way]:
        detour = np.eye(4)
        detour[:3, 3] = place
        add(detour, detour, ball)
    drive.later = len(drive.truth)
    for k in range(-AROUND, AROUND + 1):
        if not (0 <= shown + k < len(truth) and 0 <= second + k < len(truth)
                and second + k > first + AROUND):
            continue
        for pose, scan in chunk_submaps(folder, shown + k):
            add(truth[second] @ np.linalg.inv(truth[shown]) @ truth[shown + k] @ pose,
                start @ odometry[second] @ np.linalg.inv(odometry[shown]) @ odometry[shown + k]
                @ pose, scan)
    drive.truth, drive.odometry = np.array(drive.truth), np.array(drive.odometry)
    drive.travel = distance_walked(drive.odometry)
    at = drive.odometry[:, :3, 3]
    for k in range(drive.earlier, drive.later):
        apart = np.linalg.norm(at - at[k], axis=1)
        assert np.delete(apart, k).min() > RADIUS, 'the way between comes near something'
    assert np.linalg.norm(np.diff(at, axis=0), axis=1).max() < 100.0, 'a jump'
    drive.drift = run.pose_error(np.linalg.inv(truth[first]) @ start @ odometry[second], truth,
                                 first, second)
    return drive


def run_loop(job):
    root, number, methods, elsewhere = job
    run.RADIUS = RADIUS
    folder = session(root)
    truth = read_poses(folder / 'session-mlc_poses.mrp')
    loops = read_loops(folder, truth)
    drive = make_drive(folder, loops, number, elsewhere)
    if drive is None:
        return []
    last = len(drive.truth) - 1
    middle = (drive.later + last) // 2
    nearest = min(range(drive.earlier), key=lambda i: np.linalg.norm(
        (drive.truth[i] - drive.truth[middle])[:3, 3]))
    window = [k for k in range(nearest - run.WINDOW, nearest + run.WINDOW + 1)
              if 0 <= k < drive.earlier]
    overlap = sim.true_overlap(drive, window, range(middle, middle - run.WINDOW, -1))
    rows = []
    for method in methods:
        start, logs = time.perf_counter(), []
        with tempfile.TemporaryDirectory() as tmp:
            tmp = Path(tmp)
            if method == 'none':
                edges = []
            else:
                overrides = OVERRIDES.get(method)
                if overrides is None:
                    found = run.external_edges(drive, method)
                    run.write_edges(tmp / 'fixed.csv', found)
                    edges = found
                else:
                    _, edges, logs = run.backend(
                        drive, tmp, {'range_of_searching_loop_closure': RADIUS, **overrides})
        errors = [run.pose_error(t, drive.truth, i, q) for i, q, _, t in edges]
        rows.append({
            'recording': Path(root).name, 'loop': list(loops[number]), 'elsewhere': elsewhere,
            'method': method, 'submaps': last + 1, 'overlap': round(overlap, 3),
            'apart_m': round(float(np.linalg.norm(
                (drive.truth[nearest] - drive.truth[middle])[:3, 3])), 1),
            'drift_m': round(drive.drift[0], 2), 'drift_deg': round(drive.drift[1], 2),
            'edges': [[int(i), int(q)] for i, q, _, _ in edges],
            'fitness': [round(float(f), 4) for _, _, f, _ in edges],
            'errors': [[round(m, 3), round(d, 2)] for m, d in errors],
            'seconds': round(time.perf_counter() - start, 1),
            'verdicts': [m.split(': ', 1)[1] for m in logs if m.startswith('low_overlap_loop ')]})
    return rows


def main():
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('roots', nargs='+')
    parser.add_argument('--methods', nargs='+', default=[
        'none', 'new', 'new_outdoor', 'lidar_slam', 'lidar_slam_open', 'icp_lio_sam',
        'icp_lio_sam_open', 'kiss', 'kiss_open'])
    parser.add_argument('--elsewhere', action='store_true')
    parser.add_argument('--jobs', type=int, default=multiprocessing.cpu_count())
    parser.add_argument('--out', required=True)
    parser.add_argument('--resume', action='store_true', help='keep the drives in --out')
    args = parser.parse_args()
    work, names = [], []
    for root in args.roots:
        folder = session(root)
        loops = read_loops(folder, read_poses(folder / 'session-mlc_poses.mrp'))
        work += [(root, k, args.methods, args.elsewhere) for k in range(len(loops))]
        names += [(Path(root).name, tuple(loop)) for loop in loops]
    done = set()
    if args.resume and Path(args.out).exists():
        done = {(r['recording'], tuple(r['loop']))
                for r in map(json.loads, Path(args.out).read_text().splitlines())}
    work = [w for w, name in zip(work, names) if name not in done]
    # A process per drive gives its memory back, and one that is killed ends the run with an error.
    with ProcessPoolExecutor(args.jobs, multiprocessing.get_context('spawn'),
                             max_tasks_per_child=1) as pool, \
            open(args.out, 'a' if args.resume else 'w') as stream:
        for finished in as_completed([pool.submit(run_loop, w) for w in work]):
            rows = finished.result()
            for row in rows:
                stream.write(json.dumps(row) + '\n')
                print(row['loop'], row['method'], row['overlap'], row['apart_m'], row['drift_m'],
                      row['edges'], row['errors'], row['seconds'], file=sys.stderr, flush=True)
            stream.flush()


if __name__ == '__main__':
    main()
