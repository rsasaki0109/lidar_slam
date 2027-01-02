"""How far across a session lies off the map, next to how far the sessions of the map lie off each
other (roadmap "Calling off a session that drifted slowly").

  measure.py STORE OUT.jsonl [--ks K ...] [--variants natural,drift1.5,...] [--jobs 2]

For every session K >= 1 of STORE, on the map of the sessions 0..K-1: the offsets cell by cell
(update_assessment.horizontal_offsets) of the session where the store holds it and displaced as
repair_eval.py does (driftA, yawA: up to A m at its farthest submap), and the same of the earlier sessions
1..K-1, each against the ones before it. `error_m`: the RMSE, the median and the share over 1 m of the
displacement, over the submaps that share ground with an earlier session. No ground truth is used. Resumable.
Needs lidarslam with rule.patch applied (StructureMap), which was not adopted.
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
sys.path.insert(0, str(HERE.parent / 'alignment'))
NEAR_M, NEAR_Z_M, CELL_M, REFERENCES = 10.0, 2.0, 20.0, 8


def lengths(offsets):
    return [[round(float(np.hypot(x, y)), 3), n] for x, y, n in offsets.values()]


def case(job):
    from repair_eval import displaced
    from scipy.spatial import cKDTree
    from lidarslam import _core
    from lidarslam.height_check import submap_poses
    from lidarslam.store import Store
    from lidarslam.update_assessment import horizontal_offsets, StructureMap
    path, k, variants, seed = job
    began = time.time()
    store = Store.open(path)
    entries = store.map_sessions
    dirs, extra = store._session_args(entries[:k])
    before = _core.store_points(dirs, **extra)
    directories = [str(store.session_dir(e['id'])) for e in entries[:k + 1]]
    transforms = [np.asarray(e.get('store_from_session', np.eye(4)), dtype=float) for e in entries[:k + 1]]
    placed = submap_poses(directories, transforms)
    earlier = np.concatenate([p[:, :3, 3] for p in placed[:k]])
    poses = placed[k]
    near = np.array([any(abs(earlier[i, 2] - z) <= NEAR_Z_M for i in found) for found, z in
                     zip(cKDTree(earlier[:, :2]).query_ball_point(poses[:, :2, 3], NEAR_M), poses[:, 2, 3])])
    chosen = sorted(set(np.linspace(1, k - 1, min(k - 1, REFERENCES)).round().astype(int).tolist())) if k > 1 else []
    others = {j: lengths(horizontal_offsets(before, before, j, CELL_M)) for j in chosen}
    laid = StructureMap(before, k)
    del before
    rows = []
    for variant in variants:
        at = poses if variant == 'natural' else displaced(poses, k + seed, variant)
        own = _core.store_points([directories[k]], transforms=[transforms[k]], optimized_poses=[list(at)])
        own['session'] = np.full(len(own['state']), k)
        moved = np.hypot(*(at - poses)[:, :2, 3].T)[near]
        rows.append({'store': '/'.join(Path(path).parts[-2:]), 'k': k, 'variant': variant,
                     'shared_submaps': int(near.sum()),
                     'error_m': [round(float(v), 3) for v in (np.sqrt(np.mean(moved ** 2)), np.median(moved),
                                                              np.mean(moved > 1))] if near.any() else None,
                     'cells': lengths(laid.offsets(own, CELL_M)), 'earlier': others})
    return rows, round(time.time() - began)


def main():
    from lidarslam.store import Store
    parser = argparse.ArgumentParser()
    parser.add_argument('store')
    parser.add_argument('out')
    parser.add_argument('--ks', nargs='*', type=int)
    parser.add_argument('--variants', default='natural,drift1.5,drift2,drift3,drift5,yaw1.5')
    parser.add_argument('--seed', type=int, default=0, help='other shapes of the drift')
    parser.add_argument('--jobs', type=int, default=2)
    args = parser.parse_args()
    out = Path(args.out)
    name = '/'.join(Path(args.store).parts[-2:])
    done = {json.loads(line)['k'] for line in out.read_text().splitlines()
            if json.loads(line)['store'] == name} if out.is_file() else set()
    jobs = [(args.store, k, args.variants.split(','), args.seed) for k in
            (args.ks or range(1, len(Store.open(args.store).map_sessions))) if k not in done]
    with ProcessPoolExecutor(args.jobs, multiprocessing.get_context('spawn'), max_tasks_per_child=1) as pool:
        for future in as_completed([pool.submit(case, job) for job in jobs]):
            rows, seconds = future.result()
            with out.open('a') as file:
                file.writelines(json.dumps(row) + '\n' for row in rows)
            print(name, rows[0]['k'], f'{seconds} s', flush=True)


if __name__ == '__main__':
    main()
