"""Does `store repair` bring displaced sessions back on Oxford Spires? (roadmap "The repair and the
persistent layer at a second site")

  second_site_repair.py STORE GT_DIR OUT_DIR SEQUENCE ... [--ks K ...] [--jobs 2]

One SEQUENCE per session of STORE, in order. For every K >= 1 a store of the sessions 0..K (hard links) gets
session K as committed, drifted and turned by 3 m, and the shipped `repair` runs on it.
OUT_DIR/K_VARIANT.json has what it did, the horizontal RMSE before and after over K's submaps that
share ground with an earlier session and over all, and the heading left.
"""
import argparse
from concurrent.futures import as_completed, ProcessPoolExecutor
import json
import multiprocessing
import os
from pathlib import Path
import shutil
import sys
import time

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE.parent / 'lifelong' / 'alignment'))
VARIANTS = ('natural', 'drift3', 'yaw3')
NEAR_M, NEAR_Z_M = 10.0, 2.0


def cut_store(source, k, poses, target):
    """The sessions 0..k of a store, hard linked, the last of them at ``poses``."""
    from lidarslam.store import Store
    store = Store.open(source)
    shutil.rmtree(target, ignore_errors=True)
    shutil.copytree(source, target, copy_function=os.link,
                    ignore=lambda d, names: {'export'} & set(names))
    index = json.loads((Path(source) / 'store.json').read_text())
    index['sessions'] = index['sessions'][:k + 1]
    (Path(target) / 'store.json').unlink()  # a link: never write through it
    (Path(target) / 'store.json').write_text(json.dumps(index))
    for entry in store.sessions[k + 1:]:
        shutil.rmtree(Path(target) / 'sessions' / entry['id'])
    if poses is not None:
        path = Path(target) / 'sessions' / store.sessions[k]['id'] / 'store_submap_poses.npy'
        path.unlink(missing_ok=True)
        np.save(path, poses, allow_pickle=False)
    return Store.open(target)


def placed(store):
    from lidarslam.height_check import submap_poses
    entries = store.map_sessions
    return submap_poses([str(store.session_dir(e['id'])) for e in entries],
                        [np.asarray(e.get('store_from_session', np.eye(4)), dtype=float) for e in entries])


def heading(poses, reference):
    turn = np.einsum('nij,nkj->nik', poses[:, :3, :3], reference[:, :3, :3])
    return np.degrees(np.arctan2(turn[:, 1, 0] - turn[:, 0, 1], turn[:, 0, 0] + turn[:, 1, 1]))


def case(job):
    from repair_eval import displaced
    from scipy.spatial import cKDTree
    from lidarslam import _core, session_repair as sr
    from lidarslam.update_assessment import horizontal_offsets
    source, out, k, variant, truth, to_truth, seed = job
    path = Path(out) / f'{k:04d}_{variant}.json'
    if path.is_file():
        return
    began = time.time()
    from lidarslam.store import Store
    committed = placed(Store.open(source))
    poses = committed[k]
    start = poses if variant == 'natural' else displaced(poses, k + seed, variant)
    work = Path(out) / f'store_{k}_{variant}'
    store = cut_store(source, k, None if variant == 'natural' else start, work)
    earlier = np.concatenate([p[:, :3, 3] for p in committed[:k]])
    near = np.array([any(abs(earlier[i, 2] - z) <= NEAR_Z_M for i in found) for found, z in
                     zip(cKDTree(earlier[:, :2]).query_ball_point(poses[:, :2, 3], NEAR_M), poses[:, 2, 3])])
    dirs, extra = store._session_args(store.map_sessions[:k])
    before = _core.store_points(dirs, **extra)
    entry = store.map_sessions[-1]

    def cells(at, before):
        own = _core.store_points([str(store.session_dir(entry['id']))],
                                 transforms=[np.asarray(entry.get('store_from_session', np.eye(4)))],
                                 optimized_poses=[list(at)])
        own['session'] = np.full(len(own['state']), k)
        return horizontal_offsets(before, own, k, sr.ASSESS['cell_m'])

    fit = cells(start, before)
    del before
    row = {'k': k, 'variant': variant, 'submaps': len(poses), 'shared_submaps': int(near.sum()),
           'cells': sum(v[2] >= sr.DEFAULTS['min_points'] for v in fit.values()),
           'offsets_m': sorted(round(float(np.hypot(v[0], v[1])), 3) for v in fit.values()
                               if v[2] >= sr.ASSESS['min_structure_points'])}
    row['repair'] = sr.repair(store)
    end = placed(store)[-1] if row['repair']['repaired'] else start
    row['heading_left_deg'] = [round(float(np.median(np.abs(heading(p, poses)[near]))), 3) if near.any()
                               else None for p in (start, end)]
    row['height_moved_m'] = round(float(np.abs(end[:, 2, 3] - start[:, 2, 3]).max()), 4)
    if near.any():  # from where the session was committed
        row['from_committed_m'] = [round(float(np.sqrt(np.mean(np.sum(
            (p - poses)[near, :2, 3] ** 2, axis=1)))), 4) for p in (start, end)]
    if truth is not None:
        rotation, translation = to_truth
        index, target = truth
        for name, chosen in (('shared', near[index]), ('all', np.ones(len(index), dtype=bool))):
            row[f'rmse_{name}_m'] = [
                round(float(np.sqrt(np.mean(np.sum((p[index, :3, 3] @ rotation.T + translation - target)
                                                   [chosen, :2] ** 2, axis=1)))), 4)
                if chosen.any() else None for p in (start, end)]
            row[f'scored_{name}'] = int(chosen.sum())
    shutil.rmtree(work)
    row['wall_s'] = round(time.time() - began, 1)
    path.write_text(json.dumps(row))
    print(json.dumps({key: v for key, v in row.items() if key != 'offsets_m'}), flush=True)


def main():
    from spires_ape import collect, transform
    from lidarslam.store import Store
    parser = argparse.ArgumentParser()
    parser.add_argument('store')
    parser.add_argument('gt')
    parser.add_argument('out')
    parser.add_argument('sequences', nargs='*', help='none: no ground truth is used')
    parser.add_argument('--seed', type=int, default=0, help='other shapes of the drift')
    parser.add_argument('--ks', nargs='*', type=int)
    parser.add_argument('--variants', default=','.join(VARIANTS))
    parser.add_argument('--jobs', type=int, default=2)
    args = parser.parse_args()
    store = Store.open(args.store)
    ids = [e['id'] for e in store.sessions]
    if [e['id'] for e in store.map_sessions] != ids:
        raise SystemExit('every session must be anchored')
    data = collect(store, args.gt, args.sequences) if args.sequences else {}
    to_truth = transform(data) if data else None
    Path(args.out).mkdir(parents=True, exist_ok=True)
    jobs = [(args.store, args.out, k, variant,
             (data[ids[k]]['index'], data[ids[k]]['truth']) if ids[k] in data else None, to_truth, args.seed)
            for k in (args.ks or range(1, len(ids))) for variant in args.variants.split(',')
            if variant == 'natural' or not data or ids[k] in data]
    with ProcessPoolExecutor(args.jobs, multiprocessing.get_context('spawn'), max_tasks_per_child=1) as pool:
        for done in as_completed([pool.submit(case, job) for job in jobs]):
            done.result()


if __name__ == '__main__':
    main()
