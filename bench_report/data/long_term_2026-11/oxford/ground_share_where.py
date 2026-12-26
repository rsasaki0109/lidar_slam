"""Where the floor changes the NCLT updates (diagnostic after scoring; not preregistered).

  ground_share_where.py STORE GT_DIR OUT.json KIND FIRST UPDATE   (a store with one update)

The update's vertical error against truth, and against the first session's own error at its nearest
submap (within 10, 30 and 60 m): what the update adds to the map it is placed in.
"""
import json
from pathlib import Path
import sys

import numpy as np
from scipy.spatial import cKDTree

from ground_share_eval import place, submap_stamps, truth_at, umeyama


def main(store_path, gt_dir, out, kind, first, update):
    from lidarslam import height_check
    from lidarslam.store import Store
    floor = height_check.GROUND_MIN_SHARE
    store = Store.open(store_path)
    a, b = store.sessions[:2]
    base, new = str(store.session_dir(a['id'])), str(store.session_dir(b['id']))
    aligned = dict(store._aligned_sessions())
    inside, truth = truth_at(kind, gt_dir, first, submap_stamps(base))
    placed = height_check.submap_poses([base], [aligned[base]])[0][inside, :3, 3]
    r, t = umeyama(placed, truth)[:2]
    up = np.sign(r[2, 2])  # NCLT's truth has z down; errors here are z up
    base_error = up * (placed @ r.T + t - truth)[:, 2]
    tree = cKDTree(truth[:, :2])
    inside, truth = truth_at(kind, gt_dir, update, submap_stamps(new))
    distance, nearest = tree.query(truth[:, :2])
    anchor = np.asarray(b.get('store_from_session_uncorrected', b['store_from_session']), float)
    result = {'update': update,
              'first_session_vertical_rmse_m': round(float(np.sqrt(np.mean(base_error ** 2))), 3)}
    rms = lambda e: round(float(np.sqrt(np.mean(e ** 2))), 3) if len(e) else None  # noqa: E731
    errors = {}
    for name, share in (('without', 0.0), ('with', floor)):
        p, _ = place(height_check, [(base, aligned[base])], new, anchor, share)
        e = up * (p[inside] @ r.T + t - truth)[:, 2]
        errors[name] = e
        result[name] = {'vertical_rmse_m': rms(e), **{
            f'relative_rmse_{m}m': rms((e - base_error[nearest])[distance < m]) for m in (10, 30, 60)}}
    result['submaps_within_m'] = {m: int((distance < m).sum()) for m in (10, 30, 60)}
    moved = np.abs(errors['with'] - errors['without']) > 0.02
    result['submaps'] = len(moved)
    result['moved_over_0.02m'] = int(moved.sum())
    result['moved_median_distance_m'] = round(float(np.median(distance[moved])), 1) if moved.any() else None
    result['moved_mean_error_without_with_m'] = [
        round(float(errors[n][moved].mean()), 3) for n in ('without', 'with')] if moved.any() else None
    Path(out).write_text(json.dumps(result, indent=1) + '\n')
    print(json.dumps(result))


if __name__ == '__main__':
    main(*sys.argv[1:])
