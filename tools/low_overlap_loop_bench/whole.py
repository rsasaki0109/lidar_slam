"""Whole recordings of the data of real.py: do the loops close as the drift builds up?

The recording's own odometry goes in from the first to the last metre. After every loop the graph
is optimized, and the next places are looked for at the corrected poses. Three measures:

  gap    the error between the two ends of every annotated loop in the final trajectory;
  loops  the loop edges found, against the trajectory after the annotated loops were closed;
  ate    the distance to that trajectory between the first and the last annotated loop.

That trajectory is no survey: between two annotated loops it is the odometry, bent to fit. A loop
is therefore judged only near annotated ones (NEAR chunks at both ends), and counted as wrong only
when it is clearly off (WRONG).

  python whole.py DIR... --methods none new lidar_slam --cache clouds --out results.jsonl
"""

from __future__ import annotations

import argparse
from concurrent.futures import as_completed, ProcessPoolExecutor
import json
import multiprocessing
from pathlib import Path
import sys
import tempfile
import time
from types import SimpleNamespace

import numpy as np

import real
import run
from whole_summary import closed

MIN_TRAVEL = 130.0  # m; twice RADIUS and a bit: the street just walked is not a loop
STRIDE = 4          # every 4th submap, 6 m, looks for loops
NEAR = 8            # chunks of about 8 m
SECOND = 1e3        # added to the fitness of the second rule's loops, so that the first's stay
WRONG = (2.0, 5.0)  # m, deg
# The rules outside graph_based_slam, with the published fitness limit and the one from 0013.
EXTERNAL = {'icp_lio_sam': lambda d, q: run.icp_lio_sam(d, q, 0.3),
            'icp_lio_sam_tuned': lambda d, q: run.icp_lio_sam(d, q, 1.2156),
            'kiss': run.kiss, 'kiss_open': lambda d, q: run.kiss(d, q, 0.0),
            # Both rules (plan_both_rules.txt); these need low_overlap_module.cpp.
            'both': lambda d, q: both(d, q), 'both_checked': lambda d, q: both(d, q),
            'low_overlap': lambda d, q: low_overlap(d, q)}
OVERRIDES = {**real.OVERRIDES,
             # The fitness limit chosen on 0013 with real_summary.py (thresholds.json).
             'lidar_slam_tuned': {'threshold_loop_closure_score': 16.8983},
             'new_prune': {**real.OVERRIDES['new'], 'loop_prune_inconsistent': True},
             'new_outdoor_prune': {**real.OVERRIDES['new_outdoor'],
                                   'loop_prune_inconsistent': True}}
# With the option made for it instead of CORRECTED. street: what the note recommends there.
# lidar_slam_car: the loop search of lidarslam_urbannav_hk.yaml, made for a car that comes back
# with a large drift.
OPTIMIZED = {'street': {**OVERRIDES['new_outdoor_prune'], 'loop_search_from_optimized_poses': True},
             # LIO-SAM's rule in the backend (plan_keyframe_icp.txt).
             'keyframe_icp': {'keyframe_icp_loop_closure': True,
                              'loop_search_from_optimized_poses': True},
             'lidar_slam_car': {'loop_search_from_optimized_poses': True,
                                'loop_translation_delta_at_query': True,
                                'loop_coarse_alignment': True, 'threshold_loop_closure_score': 1.0,
                                'gicp_max_correspondence_distance': 3.0}}
# Parameter files as they are.
PRESETS = {'street_walking': run.ROOT / 'ros/lidarslam/param/lidarslam_street_walking.yaml'}
# Looks for loops at the optimized poses; the window is so wide that no submap is ever dropped.
CORRECTED = {'causal_trajectory_output': True, 'drop_covered_submaps': True,
             'drop_covered_window': 1000000}


class Clouds:
    """The submaps' points in one file, read when needed."""

    def __init__(self, path, first, last):
        self.points = np.load(path, mmap_mode='r')
        self.starts = np.load(path.with_suffix('.starts.npy'))[first:last + 1]

    def __len__(self):
        return len(self.starts) - 1

    def __getitem__(self, k):
        if k >= len(self):
            raise IndexError
        return np.array(self.points[self.starts[k]:self.starts[k + 1]], dtype=np.float64)


def prepare(root, cache):
    """Write the submaps of a recording to the cache once."""
    folder, name = real.session(root), Path(root).name
    if (cache / f'{name}.poses.npz').exists():
        return
    truth = real.read_poses(folder / 'session-mlc_poses.mrp')
    odometry = real.read_poses(folder / 'session_ini_poses.mri')
    trues, assumed, chunks, clouds = [], [], [], []
    for chunk in range(len(truth)):
        for pose, scan in real.chunk_submaps(folder, chunk):
            at = odometry[chunk] @ pose
            if assumed and np.linalg.norm((at - assumed[-1])[:3, 3]) < 1.1:
                continue
            trues.append(truth[chunk] @ pose)
            assumed.append(at)
            chunks.append(chunk)
            clouds.append(scan.astype(np.float32))
    np.save(cache / f'{name}.npy', np.concatenate(clouds))
    np.save(cache / f'{name}.starts.npy', np.r_[0, np.cumsum([len(c) for c in clouds])])
    np.savez(cache / f'{name}.poses.npz', truth=trues, odometry=assumed, chunks=chunks)


def ate(poses, truth):
    a, b = poses[:, :3, 3], truth[:, :3, 3]
    u, _, vt = np.linalg.svd((a - a.mean(0)).T @ (b - b.mean(0)))
    r = vt.T @ np.diag([1, 1, np.linalg.det(vt.T @ u.T)]) @ u.T
    return float(np.sqrt(np.mean(np.sum(((a - a.mean(0)) @ r.T + b.mean(0) - b) ** 2, axis=1))))


def optimize(odometry, edges, start):
    """The chain of the odometry and the loops, weighted as run.backend does."""
    import gtsam
    noise = gtsam.noiseModel.Diagonal.Sigmas(np.repeat([1e-3, 1e-2], 3))
    graph, values = gtsam.NonlinearFactorGraph(), gtsam.Values()
    graph.add(gtsam.PriorFactorPose3(0, gtsam.Pose3(start[0]), noise))
    for k, pose in enumerate(start):
        values.insert(k, gtsam.Pose3(pose))
        if k:
            step = np.linalg.inv(odometry[k - 1]) @ odometry[k]
            graph.add(gtsam.BetweenFactorPose3(k - 1, k, gtsam.Pose3(step), noise))
    for i, q, _, t in edges:
        graph.add(gtsam.BetweenFactorPose3(i, q, gtsam.Pose3(t), noise))
    result = gtsam.LevenbergMarquardtOptimizer(graph, values).optimize()
    return np.array([result.atPose3(k).matrix() for k in range(len(start))])


def low_overlap(drive, query):
    """The backend's low_overlap_loop_closure with the limits for streets, for one query."""
    from low_overlap_module import close_loop  # low_overlap_module.cpp

    def scans(indices):
        return [(drive.scans[k], drive.odometry[k]) for k in indices]
    source, best = scans(k for k in range(query, query - run.WINDOW, -1) if k >= 0), None
    for index in run.candidates(drive, query):
        accepted, t, score, rmse = close_loop(
            source, scans(run.around(drive, index, query, run.WINDOW)),
            drive.travel[query] - drive.travel[index], 0.75, 0.03)
        if accepted and (best is None or score > best[0]):
            best = score, index, t, rmse
    return best and (best[1], best[2], best[3] ** 2 + 20.0 / best[0])


def both(drive, query):
    """LIO-SAM's rule and, where it finds nothing, the low-overlap one, which ranks below it."""
    found = run.icp_lio_sam(drive, query)
    if found is not None:
        return found
    found = low_overlap(drive, query)
    return found and (*found[:2], SECOND + found[2])


def external_edges(drive, step, check=False):
    """run.external_edges, but every new loop corrects the poses the next one starts from.

    check: take out the second rule's loops that do not agree with a new one of the first rule.
    """
    run.MIN_TRAVEL, run.RADIUS = MIN_TRAVEL, real.RADIUS
    now = SimpleNamespace(odometry=np.array(drive.odometry), scans=drive.scans,
                          travel=real.distance_walked(drive.odometry))
    edges = []
    for query in range(0, len(drive.odometry), STRIDE):
        found = step(now, query) if run.candidates(now, query) else None
        if found is None:
            continue
        index, t, fitness = found
        before = list(edges)
        run._add_edge(edges, (index, query, fitness,
                              np.linalg.inv(now.odometry[index]) @ t @ now.odometry[query]))
        if len(before) == len(edges) and all(a is b for a, b in zip(before, edges)):
            continue
        solved = optimize(drive.odometry[:query + 1], edges, now.odometry[:query + 1])
        if check and fitness < SECOND:
            agree = [e for e in edges if e[2] < SECOND or closed(
                run.pose_error(e[3], solved, e[0], e[1]))]
            if len(agree) < len(edges):
                edges = agree
                solved = optimize(drive.odometry[:query + 1], edges, now.odometry[:query + 1])
        now.odometry[query + 1:] = (solved[-1] @ np.linalg.inv(drive.odometry[query])
                                    @ drive.odometry[query + 1:])
        now.odometry[:query + 1] = solved
    return edges


def run_whole(job):
    root, method, cache, (first, last), poses_to = job
    name, folder = Path(root).name, real.session(root)
    data = np.load(cache / f'{name}.poses.npz')
    chunks = data['chunks']
    part = slice(*np.searchsorted(chunks, (first, last + 1)))
    chunks, truth, odometry = chunks[part], data['truth'][part], data['odometry'][part]
    clouds = Clouds(cache / f'{name}.npy', part.start, part.stop)
    drive = SimpleNamespace(truth=truth, odometry=odometry, scans=clouds)
    loops = real.read_loops(folder, real.read_poses(folder / 'session-mlc_poses.mrp'))
    # A chunk in which the car stood still has no submap, so a loop at it cannot be measured.
    loops = [p for p in loops if set(p) <= set(chunks.tolist())]
    start, edges, poses, log = time.perf_counter(), [], odometry, []
    if method in EXTERNAL:
        edges = external_edges(drive, EXTERNAL[method], method == 'both_checked')
        if edges:
            poses = optimize(odometry, edges, odometry)
    elif method in PRESETS:
        with tempfile.TemporaryDirectory(dir=cache) as tmp:
            poses, edges, log = run.backend(drive, Path(tmp), {
                'submap_cloud_spill_path': str(Path(tmp) / 'spill')}, preset=PRESETS[method])
    elif method != 'none':
        with tempfile.TemporaryDirectory(dir=cache) as tmp:
            poses, edges, log = run.backend(drive, Path(tmp), {
                'range_of_searching_loop_closure': real.RADIUS,
                'distance_loop_closure': MIN_TRAVEL, 'loop_search_query_stride': STRIDE,
                'submap_cloud_spill_path': str(Path(tmp) / 'spill'),
                **(OPTIMIZED.get(method) or {**CORRECTED, **OVERRIDES[method]})})
    middle = {c: int(np.flatnonzero(chunks == c)[(chunks == c).sum() // 2])
              for c in {c for p in loops for c in p}}

    def judged(i, q):
        return any(abs(chunks[i] - a) <= NEAR and abs(chunks[q] - b) <= NEAR for a, b in loops)
    found = [[int(i), int(q), round(float(f), 4), *np.round(run.pose_error(t, truth, i, q), 3),
              judged(i, q)] for i, q, f, t in edges]
    gaps = [run.pose_error(np.linalg.inv(poses[middle[a]]) @ poses[middle[b]], truth,
                           middle[a], middle[b]) for a, b in loops]
    span = slice(min(middle.values()), max(middle.values()) + 1)
    if poses_to:
        np.save(Path(poses_to) / f'{name}_{method}.npy', poses)
    return {'recording': name, 'method': method, 'submaps': len(chunks),
            'loops': [list(p) for p in loops],
            'gaps': np.round(gaps, 3).tolist(), 'ate': round(ate(poses[span], truth[span]), 3),
            'verdicts': [m.split(': ', 1)[1] for m in log if m.startswith('low_overlap_loop ')],
            'edges': found, 'seconds': round(time.perf_counter() - start, 1)}


def main():
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('roots', nargs='+')
    parser.add_argument('--methods', nargs='+',
                        default=['none', *OVERRIDES, *OPTIMIZED, *PRESETS, *EXTERNAL])
    parser.add_argument('--cache', type=Path, required=True, help='directory for the submaps')
    parser.add_argument('--chunks', nargs=2, type=int, default=(0, 10 ** 6), help='only these')
    parser.add_argument('--keep-poses', help='directory for the trajectories')
    parser.add_argument('--jobs', type=int, default=multiprocessing.cpu_count())
    parser.add_argument('--out', required=True)
    parser.add_argument('--resume', action='store_true', help='keep the runs in --out')
    args = parser.parse_args()
    for folder in filter(None, (args.cache, args.keep_poses)):
        Path(folder).mkdir(parents=True, exist_ok=True)
    done, failed = set(), []
    if args.resume and Path(args.out).exists():
        done = {(r['recording'], r['method'])
                for r in map(json.loads, Path(args.out).read_text().splitlines())}
    work = [(root, m, args.cache, args.chunks, args.keep_poses) for m in args.methods
            for root in args.roots if (Path(root).name, m) not in done]
    with ProcessPoolExecutor(args.jobs, multiprocessing.get_context('spawn'),
                             max_tasks_per_child=1) as pool, \
            open(args.out, 'a' if args.resume else 'w') as stream:
        for ready in [pool.submit(prepare, root, args.cache) for root in args.roots]:
            ready.result()
        for finished in as_completed([pool.submit(run_whole, w) for w in work]):
            if finished.exception():  # the other runs take hours: keep them
                failed.append(finished.exception())
                print('FAILED', repr(failed[-1]), file=sys.stderr, flush=True)
                continue
            row = finished.result()
            stream.write(json.dumps(row, default=float) + '\n')
            stream.flush()
            gaps = np.array(row['gaps'])
            wrong = [e for e in row['edges'] if e[5] and (e[3] > WRONG[0] or e[4] > WRONG[1])]
            print(row['recording'], row['method'], 'ate', row['ate'], 'gap median',
                  np.median(gaps[:, 0]) if len(gaps) else None, 'edges', len(row['edges']),
                  'judged', sum(bool(e[5]) for e in row['edges']), 'wrong', len(wrong),
                  row['seconds'], file=sys.stderr, flush=True)

    if failed:
        raise SystemExit(f'{len(failed)} of {len(work)} runs failed')


if __name__ == '__main__':
    main()
