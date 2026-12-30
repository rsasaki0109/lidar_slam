"""Repair sessions that lie off the store by aligning them in rounds (roadmap "Repairing a session
that lies off the store").

  repair_eval.py STORE BENCH RUNS_PREFIX DAYS OUT_DIR [K ...] [--variants ...] [--rounds 3]

As align_eval.py, but each round registers the session again from where the last one put it, so a
stretch out of reach at first can follow its neighbours. Every round is run and recorded, whatever
the check of accept.py says of it. OUT_DIR/K_VARIANT.json has, per placement (as it was, after
round 1, 2, ...), the offsets from the map cell by cell and the horizontal RMSE.

Variants: natural, bendA (align_eval.py) and
  yawA    the session turned about its first submap until its farthest one is A m off, as a wrong
          heading at the anchor would leave it;
  driftA  a heading error that grows and shrinks smoothly along the way (another shape for every
          session), with the positions that follow from it, until the farthest submap is A m off, as
          odometry drifts. bendA shifts the submaps without turning them, which no drive does.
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
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE.parent / 'accuracy'))


def drift(poses, k, amplitude):
    along = np.linspace(0.0, 1.0, len(poses))
    rng = np.random.default_rng(k)
    heading = sum((rng.normal() * np.sin(np.pi * j * along) +
                   rng.normal() * (1.0 - np.cos(np.pi * j * along))) / j for j in (1, 2, 3))
    steps = np.diff(poses[:, :3, 3], axis=0)

    def turns(angle):
        c, s, o = np.cos(angle), np.sin(angle), np.zeros(len(angle))
        return np.stack([c, -s, o, s, c, o, o, o, o + 1], axis=1).reshape(-1, 3, 3)

    def driven(scale):
        # About the vertical: odometry that uses gravity does not lose the level.
        turn = turns(scale * (heading - heading[0]))
        out = poses.copy()
        out[:, :3, :3] = turn @ poses[:, :3, :3]
        moved = np.einsum('nij,nj->ni', turn[:-1], steps)
        out[1:, :3, 3] = poses[0, :3, 3] + np.cumsum(moved, axis=0)
        return out
    scale = 0.01
    for _ in range(20):
        scale *= amplitude / np.hypot(*(driven(scale) - poses)[:, :2, 3].T).max()
    return driven(scale)


def displaced(poses, k, variant):
    from align_eval import bend
    if variant.startswith('drift'):
        return drift(poses, k, float(variant.removeprefix('drift')))
    if not variant.startswith('yaw'):
        return bend(poses, k, variant)
    amplitude = float(variant.removeprefix('yaw'))
    offset = poses[:, :2, 3] - poses[0, :2, 3]
    angle = amplitude / np.hypot(*offset.T).max() * (1 if k % 2 else -1)
    c, s = np.cos(angle), np.sin(angle)
    turn = np.array([[c, -s], [s, c]])
    turned = poses.copy()
    turned[:, :2, 3] = poses[0, :2, 3] + offset @ turn.T
    turned[:, :2, :] = np.concatenate([np.einsum('ij,njk->nik', turn, poses[:, :2, :3]),
                                       turned[:, :2, 3:]], axis=2)
    return turned


def case(job):
    import align_eval
    from reopt_loo import _matcher
    from lidarslam import _core
    from lidarslam.store import Store
    shared = align_eval._SHARED
    k, variant, rounds, levelled = job
    out = Path(shared['out']) / f'{k:04d}_{variant}.json'
    if out.is_file():
        return
    began = time.time()
    store = Store.open(shared['store'])
    dirs, extra = store._session_args(store.map_sessions[:k])
    before = _core.store_points(dirs, **extra)
    rotation, translation = shared['to_truth']
    truth = shared['truth'][k]
    row = {'k': k, 'variant': variant, 'kept': [], 'cells': [], 'rmse_m': []}
    poses = displaced(shared['placed'][k], k, variant)
    track = []
    for step in range(rounds + 1):
        if step:
            found, row['tried'] = align_eval.observe(k, poses)
            row['kept'].append(len(found))
            if found:
                solver = _matcher(shared['dirs'][k], shared['transforms'][k])
                poses = np.array([np.asarray(p) for p in solver.optimize_tracking(
                    list(poses), np.eye(4), [(i, None, pose) for i, _, pose in found])[0]])
                if levelled:
                    from level import level
                    poses = level(poses, track[0])
        track.append(poses)
        row['cells'].append(align_eval.cells(before, k, poses))
        placed = poses[truth['index'], :3, 3] @ rotation.T + translation
        error = (placed - truth['truth'])[:, :2]
        row['rmse_m'].append(round(float(np.sqrt(np.mean(np.sum(error ** 2, axis=1)))), 4))
    np.savez_compressed(out.with_suffix('.npz'), poses=np.array(track))
    row['wall_s'] = round(time.time() - began, 1)
    out.write_text(json.dumps(row))
    print(json.dumps({key: v for key, v in row.items() if key != 'cells'}), flush=True)


def _init(shared):
    import align_eval
    align_eval._SHARED.update(shared)


def main():
    from store_ape import collect, umeyama
    from lidarslam.height_check import submap_poses
    from lidarslam.store import Store
    parser = argparse.ArgumentParser()
    for name in ('store', 'bench', 'runs', 'days', 'out'):
        parser.add_argument(name)
    parser.add_argument('ks', nargs='*', type=int)
    parser.add_argument('--variants', default='natural,bend1.5,bend3,yaw3')
    parser.add_argument('--rounds', type=int, default=3)
    parser.add_argument('--level', action='store_true',
                        help='every round keeps the heights and tilts of the start (level.py)')
    parser.add_argument('--jobs', type=int, default=3, help='a late session takes over 5 GB')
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
    jobs = [(k, variant, args.rounds, args.level) for k in (args.ks or range(1, len(ids)))
            for variant in args.variants.split(',')]
    with ProcessPoolExecutor(args.jobs, multiprocessing.get_context('spawn'), _init, (shared,),
                             max_tasks_per_child=1) as pool:
        for done in as_completed([pool.submit(case, job) for job in jobs]):
            done.result()


if __name__ == '__main__':
    main()
