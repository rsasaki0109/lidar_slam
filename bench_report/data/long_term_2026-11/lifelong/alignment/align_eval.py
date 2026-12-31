"""Align every session of a store to the ones before it, and measure what tells a good alignment
from a bad one (roadmap "Aligning a session to the store, with a check that can refuse").

  align_eval.py STORE BENCH RUNS_PREFIX DAYS OUT_DIR [--variants natural,bend1.5,bend3] [K ...]

DAYS is a comma-separated list, one per session. RUNS_PREFIX + DAY is the session's live run
(trajectory_optimized.tum), BENCH/gt the ground truth. For session K every STRIDE-th submap is
registered against up to REFERENCES of the sessions 0..K-1, each on its own, and the pose graph of
K is solved with them (reopt_loo.py). ``bendA`` first bends the placed session: a horizontal shift
that grows from zero to A m in the middle of the session and back.

OUT_DIR/K_VARIANT.json: the horizontal offsets of K's structure from the map before it, cell by
cell (update_assessment.horizontal_offsets), before and after; and, only for scoring, the
horizontal RMSE against the ground truth before and after, with one store-to-truth transform.
"""
import argparse
from concurrent.futures import as_completed, ProcessPoolExecutor
import json
import multiprocessing
from pathlib import Path
import sys
import time

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / 'accuracy'))

STRIDE = 5
REFERENCES = 8
CELL_M = 20.0
_SHARED = {}


def references(k):
    """Up to REFERENCES of the sessions before k, evenly spread, the first and the latest in."""
    return sorted(set(np.linspace(0, k - 1, min(k, REFERENCES)).round().astype(int).tolist()))


def bend(poses, k, variant):
    if variant == 'natural':
        return poses
    amplitude = float(variant.removeprefix('bend'))
    angle = 2.4 * k  # another direction for every session
    along = np.linspace(0.0, 1.0, len(poses))
    bent = poses.copy()
    bent[:, :2, 3] += (amplitude * np.sin(np.pi * along))[:, None] * [np.cos(angle), np.sin(angle)]
    return bent


def observe(k, start):
    from reopt_loo import MAX_OFFSET_M, MAX_YAW_DEG, _matcher, _yaw
    dirs, transforms = _SHARED['dirs'], _SHARED['transforms']
    windows = np.load(Path(dirs[k]) / 'keyframe_windows.npz', allow_pickle=False)
    queries = [(i, windows[str(i)]) for i in range(0, len(start), STRIDE)
               if str(i) in windows.files]
    found, tried = [], 0
    for other in references(k):
        matcher = _matcher(dirs[other], transforms[other])
        for i, points in queries:
            tried += 1
            result = matcher.match_with_reference(points, start[i])
            if result is None:
                continue
            pose = np.asarray(result[1])
            offset = float(np.linalg.norm(pose[:3, 3] - start[i][:3, 3]))
            if offset <= MAX_OFFSET_M and _yaw(pose, start[i]) <= MAX_YAW_DEG:
                found.append((i, other, pose))
        del matcher
    return found, tried


def cells(before, k, poses):
    """The offsets of session k, at ``poses``, from the map before it: [x, y, dx, dy, points]."""
    from lidarslam import _core
    from lidarslam.update_assessment import horizontal_offsets
    own = _core.store_points([_SHARED['dirs'][k]], transforms=[_SHARED['transforms'][k]],
                             optimized_poses=[list(poses)])
    own['session'] = np.full(len(own['state']), k)
    return [[*cell, *value] for cell, value in
            horizontal_offsets(before, own, k, CELL_M).items()]


def case(job):
    from reopt_loo import _matcher
    from lidarslam import _core
    from lidarslam.store import Store
    k, variant = job
    out = Path(_SHARED['out']) / f'{k:04d}_{variant}.json'
    if out.is_file():
        return
    store = Store.open(_SHARED['store'])
    start = bend(_SHARED['placed'][k], k, variant)
    began = time.time()
    found, tried = observe(k, start)
    row = {'k': k, 'variant': variant, 'tried': tried, 'kept': len(found),
           'register_s': round(time.time() - began, 1)}
    end = start
    if found:
        solver = _matcher(_SHARED['dirs'][k], _SHARED['transforms'][k])
        end = np.array([np.asarray(p) for p in solver.optimize_tracking(
            list(start), np.eye(4), [(i, None, pose) for i, _, pose in found])[0]])
    np.savez_compressed(out.with_suffix('.npz'), start=start, end=end,
                        index=[i for i, _, _ in found], other=[o for _, o, _ in found],
                        poses=np.array([p for _, _, p in found]).reshape(-1, 4, 4))
    began = time.time()
    dirs, extra = store._session_args(store.map_sessions[:k])
    before = _core.store_points(dirs, **extra)
    row['cells_before'] = cells(before, k, start)
    row['cells_after'] = cells(before, k, end)
    row['judge_s'] = round(time.time() - began, 1)
    truth = _SHARED['truth'].get(k)
    if truth is not None:
        rotation, translation = _SHARED['to_truth']
        for name, poses in (('before', start), ('after', end)):
            placed = poses[truth['index'], :3, 3] @ rotation.T + translation
            error = (placed - truth['truth'])[:, :2]
            row[f'rmse_{name}_m'] = round(float(np.sqrt(np.mean(np.sum(error ** 2, axis=1)))), 4)
    out.write_text(json.dumps(row))
    print(json.dumps({key: v for key, v in row.items() if not key.startswith('cells')}), flush=True)


def _init(shared):
    _SHARED.update(shared)


def main():
    from store_ape import collect, umeyama
    from lidarslam.height_check import submap_poses
    from lidarslam.store import Store
    parser = argparse.ArgumentParser()
    for name in ('store', 'bench', 'runs', 'days', 'out'):
        parser.add_argument(name)
    parser.add_argument('ks', nargs='*', type=int)
    parser.add_argument('--variants', default='natural,bend1.5,bend3')
    parser.add_argument('--jobs', type=int, default=2,
                        help='a late session takes over 5 GB')
    args = parser.parse_args()
    store = Store.open(args.store)
    entries = store.map_sessions
    ids = [e['id'] for e in store.sessions]
    if [e['id'] for e in entries] != ids:
        raise SystemExit('every session must be anchored')
    days = args.days.split(',')
    dirs = [str(store.session_dir(e['id'])) for e in entries]
    transforms = [np.asarray(e.get('store_from_session', np.eye(4)), dtype=float) for e in entries]
    data = collect(store, Path(args.bench), days=days,
                   runs={sid: args.runs + day for sid, day in zip(ids, days)})
    Path(args.out).mkdir(parents=True, exist_ok=True)
    shared = dict(store=args.store, out=args.out, dirs=dirs, transforms=transforms,
                  placed=submap_poses(dirs, transforms),
                  truth={i: data[sid] for i, sid in enumerate(ids)},
                  to_truth=umeyama(np.concatenate([v['store'] for v in data.values()]),
                                   np.concatenate([v['truth'] for v in data.values()])))
    jobs = [(k, variant) for k in (args.ks or range(1, len(ids)))
            for variant in args.variants.split(',')]
    # spawn, not fork: the parent's native threads deadlock forked workers (reopt_loo.py). An
    # executor, not a Pool: a Pool waits for ever for a worker killed for memory, this raises.
    with ProcessPoolExecutor(args.jobs, multiprocessing.get_context('spawn'), _init, (shared,),
                             max_tasks_per_child=1) as pool:
        for done in as_completed([pool.submit(case, job) for job in jobs]):
            done.result()


if __name__ == '__main__':
    main()
