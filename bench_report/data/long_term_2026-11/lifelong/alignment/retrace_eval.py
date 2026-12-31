"""Change evidence traced again from what the store holds, against that of the live scans (roadmap
"Tracing a repaired session's change evidence again").

  retrace_eval.py STORE OUT.jsonl [K ...] [--repairs DIR] [--jobs 3]

Session K's stored submaps, each traced from where the LiDAR was at its pose, see through the
voxels of the earlier sessions. Counted over the voxels still on the map before K:

  live       what the evidence of the live scans removes (K where it was committed)
  raw        what the stored submaps remove from there
  VARIANT    with --repairs (repair_eval.py's output): from where the repair of that case left K
  VARIANT@L  the same, only in the 20 m cells where K's structure then lies within L m of the map
             (horizontal_offsets of update_assessment; an unmeasured cell removes nothing)
  VARIANT-0  from where K was before the repair: what keeping its evidence would do

Which removals are right is asked of others: the live evidence of the next JUDGES sessions, the
first of them that decides a voxel. 'stood' is a removal it calls standing, 'left' one it calls
gone.
"""
import argparse
from concurrent.futures import as_completed, ProcessPoolExecutor
import json
import multiprocessing
from pathlib import Path
import sys
import time

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))

VOXEL_M = 0.15
JUDGES = 3
CELL_M = 20.0


def keys(session, submap, local):
    """One integer for each voxel of a stored submap."""
    local = np.asarray(local, dtype=np.int64) + (1 << 13)
    if len(local) and (local.min() < 0 or local.max() >= 1 << 14):
        raise ValueError('a voxel is out of range')
    out = (np.asarray(session, dtype=np.int64) << 14) | np.asarray(submap, dtype=np.int64)
    for axis in range(3):
        out = (out << 14) | local[:, axis]
    return out


def judged(store, sessions, k, on_map):
    """The voxels of ``on_map`` the sessions after k decide, and whether they call them gone."""
    decided = np.zeros(len(on_map), dtype=np.int8)
    for entry in sessions[k + 1:k + 1 + JUDGES]:
        with np.load(store.session_dir(entry['id']) / 'map_change_evidence.npz') as saved:
            rows = saved['rows']
        rows = rows[(rows[:, 0] < k) & (rows[:, 8] > 0)]
        at = keys(rows[:, 0], rows[:, 1], rows[:, 2:5])
        where = np.searchsorted(on_map, at).clip(0, len(on_map) - 1)
        found = (on_map[where] == at) & (decided[where] == 0)
        decided[where[found]] = rows[found, 8]
    return decided


def fitting(cells, limit):
    """The cells of repair_eval.py's record whose structure lies within ``limit`` of the map."""
    return {(c[0], c[1]) for c in cells if c[4] >= 100 and np.hypot(c[2], c[3]) <= limit}


def case(path, k, repairs, limits, before, levelled):
    from lidarslam import _core
    from lidarslam.height_check import submap_poses
    from lidarslam.relocalization import pose_matrix
    from lidarslam.store import Store
    began = time.time()
    store = Store.open(path)
    sessions = store.map_sessions[:k + 1]
    dirs = [str(store.session_dir(e['id'])) for e in sessions]
    transforms = [np.asarray(e.get('store_from_session', np.eye(4)), dtype=float) for e in sessions]
    poses = submap_poses(dirs, transforms)
    earlier, extra = store._session_args(sessions[:-1])
    points = _core.store_points(earlier, **extra)
    keep = points['state'] == 0
    placed = np.concatenate(poses[:-1])
    first = np.r_[0, np.cumsum([len(p) for p in poses[:-1]])]
    of = first[points['session'][keep]] + points['submap'][keep]
    local = np.einsum('nji,nj->ni', placed[of, :3, :3], points['xyz'][keep] - placed[of, :3, 3])
    on_map = np.unique(keys(points['session'][keep], points['submap'][keep],
                            np.floor(local / VOXEL_M)))
    del points, local, of
    with np.load(dirs[-1] + '/map_change_evidence.npz') as saved:
        if saved['references'].tolist() != [e['id'] for e in sessions[:-1]]:
            raise ValueError('other references')
        live = saved['rows']
    live = live[np.isin(keys(live[:, 0], live[:, 1], live[:, 2:5]), on_map)]
    gone = keys(*(live[live[:, 8] == 2][:, c] for c in (0, 1)), live[live[:, 8] == 2][:, 2:5])
    stands = keys(*(live[live[:, 8] == 1][:, c] for c in (0, 1)), live[live[:, 8] == 1][:, 2:5])
    decided = judged(store, store.map_sessions, k, on_map)

    def score(removed):
        said = decided[np.searchsorted(on_map, removed)]
        stood, left = int(np.sum(said == 1)), int(np.sum(said == 2))
        both = int(np.isin(removed, gone).sum())
        return {'removed': len(removed), 'stood': stood, 'left': left,
                'stood_share': round(stood / max(stood + left, 1), 4),
                'precision': round(both / max(len(removed), 1), 4),
                'recall': round(both / max(len(gone), 1), 4),
                'against': int(np.isin(removed, stands).sum())}

    with open(dirs[-1] + '/odometry_params.json') as f:
        q = json.load(f)['extrinsic_lidar2base_quat_xyzw_xyz']
    lidar = pose_matrix([*q[4:], *q[:4]])
    row = {'store': path, 'k': k, 'on_map': len(on_map), 'live': score(np.unique(gone))}

    def traced(at):
        own = _core.store_points([dirs[-1]], transforms=[transforms[-1]],
                                 optimized_poses=[list(at)])
        order = np.argsort(own['submap'], kind='stable')
        submap, xyz = own['submap'][order], np.asarray(own['xyz'], dtype='f4')[order]
        parts = np.split(np.arange(len(submap)), np.flatnonzero(np.diff(submap.astype(int))) + 1)
        evidence = _core.MapChangeEvidence(dirs[:-1], [list(p) for p in poses[:-1]])
        for part in parts:
            evidence.observe((at[submap[part[0]]] @ lidar)[:3, 3], xyz[part])
        rows = evidence.rows()
        rows = rows[rows[:, 8] == 2]
        new = keys(rows[:, 0], rows[:, 1], rows[:, 2:5])
        stay = np.isin(new, on_map)
        rows, new = rows[stay], new[stay]
        pose = placed[first[rows[:, 0]] + rows[:, 1]]
        centers = (np.einsum('nij,nj->ni', pose[:, :2, :3], (rows[:, 2:5] + 0.5) * VOXEL_M) +
                   pose[:, :2, 3])
        return new, np.floor(centers / CELL_M).astype(int)

    row['raw'] = score(traced(poses[-1])[0])
    for saved in sorted(Path(repairs).glob(f'{k:04d}_*.json')) if repairs else []:
        from repair import is_off, taken_round
        result = json.loads(saved.read_text())
        end = taken_round(result['cells'])
        if not end or is_off(result['cells'][end]):  # still off: it gets no evidence
            continue
        with np.load(saved.with_suffix('.npz')) as moved:
            track = moved['poses']
        variant, rmse = result['variant'], {'rmse_m': result['rmse_m'][end]}
        placement = track[end]
        if levelled:
            from level import level
            placement = level(track[end], track[0])
        removed, cell = traced(placement)
        row[variant] = {**score(removed), **rmse}
        for limit in limits:
            fits = fitting(result['cells'][end], limit)
            inside = np.array([(x, y) in fits for x, y in cell.tolist()], dtype=bool)
            row[f'{variant}@{limit:g}'] = {**score(removed[inside]), **rmse}
        if before:
            row[variant + '-0'] = {**score(traced(track[0])[0]), 'rmse_m': result['rmse_m'][0]}
    row['wall_s'] = round(time.time() - began, 1)
    return row


def main():
    from lidarslam.store import Store
    parser = argparse.ArgumentParser()
    parser.add_argument('store')
    parser.add_argument('out')
    parser.add_argument('ks', nargs='*', type=int)
    parser.add_argument('--repairs')
    parser.add_argument('--limits', type=float, nargs='*', default=[0.5])
    parser.add_argument('--before', action='store_true', help='VARIANT-0 too')
    parser.add_argument('--level', action='store_true',
                        help='keep the heights and tilts of before the repair (level.py)')
    parser.add_argument('--jobs', type=int, default=3)
    args = parser.parse_args()
    # The last session has none after it to judge its removals.
    ks = args.ks or range(1, len(Store.open(args.store).map_sessions) - 1)
    with ProcessPoolExecutor(args.jobs, multiprocessing.get_context('spawn'),
                             max_tasks_per_child=1) as pool, open(args.out, 'a') as out:
        jobs = [pool.submit(case, args.store, k, args.repairs, args.limits,
                            args.before, args.level)
                for k in ks]
        for done in as_completed(jobs):
            print(json.dumps(done.result()), file=out, flush=True)


if __name__ == '__main__':
    main()
