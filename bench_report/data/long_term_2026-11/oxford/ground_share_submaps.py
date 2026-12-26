"""What the submaps under the ground share floor measured (diagnostic after the floor was scored;
not preregistered): each compared submap's height difference to the stored ground against its true
height error, both without the height corrections.

  ground_share_submaps.py STORE GT_DIR OUT.json KIND SESSION_INDEX SEQUENCE ...
"""
import json
from pathlib import Path
import sys
import tempfile

import numpy as np

from ground_share_eval import submap_stamps, truth_at, umeyama


def main(store_path, gt_dir, out, kind, which, *sequences):
    from lidarslam import height_check
    from lidarslam.store import Store
    height_check.GROUND_MIN_SHARE = 0.0
    original, stats = height_check._compare_ground, {}

    def recorded(dz, points, owner, poses):
        for k in np.unique(owner).tolist():
            mine = dz[owner == k]
            ok = np.isfinite(mine)
            if ok.any():
                stats[k] = (int(ok.sum()), float(ok.mean()), float(np.subtract(
                    *np.percentile(mine[ok], [75, 25]))))
        return original(dz, points, owner, poses)

    height_check._compare_ground = recorded
    store, which = Store.open(store_path), int(which)
    aligned = store._aligned_sessions()
    transforms = {str(p): t for p, t in aligned}
    dirs = [str(store.session_dir(e['id'])) for e in store.sessions]
    inside, truth = truth_at(kind, gt_dir, sequences[0], submap_stamps(dirs[0]))
    placed = height_check.submap_poses([dirs[0]], [transforms[dirs[0]]])[0][inside, :3, 3]
    r, t = umeyama(placed, truth)[:2]
    entry = store.sessions[which]
    anchor = np.asarray(entry.get('store_from_session_uncorrected',
                                  entry['store_from_session']), float)
    before = [(d, transforms[d]) for d in dirs[:which] if d in transforms]
    with tempfile.TemporaryDirectory() as tmp:
        for f in Path(dirs[which]).iterdir():
            if f.name != 'store_submap_poses.npy':
                (Path(tmp) / f.name).symlink_to(f.resolve())
        reference = height_check.ground_reference(before, tmp, anchor)
        poses = height_check.submap_poses([tmp], [anchor])[0]
    d, index = reference.differences(poses)
    inside, truth = truth_at(kind, gt_dir, sequences[which], submap_stamps(dirs[which]))
    error = np.full(len(poses), np.nan)
    # NCLT's truth has z down: the sign puts the error in the store's frame, z up.
    error[inside] = np.sign(r[2, 2]) * (poses[inside, :3, 3] @ r.T + t - truth)[:, 2]
    rows = [{'submap': int(k), 'points': stats[k][0], 'share': round(stats[k][1], 4),
             'iqr_m': round(stats[k][2], 3), 'dz_m': round(float(v), 3),
             'true_dz_m': None if np.isnan(error[k]) else round(float(error[k]), 3)}
            for v, k in zip(d, index.tolist())]
    Path(out).write_text(json.dumps({'submaps': len(poses), 'compared': rows}, indent=0) + '\n')
    for name, low in (('under', True), ('over', False)):
        p = [x for x in rows if (x['share'] < 0.1) == low and x['true_dz_m'] is not None]
        if p:
            a, b = np.array([x['dz_m'] for x in p]), np.array([x['true_dz_m'] for x in p])
            print(sequences[which], name, len(p), 'median dz', round(float(np.median(a)), 3), 'true',
                  round(float(np.median(b)), 3), 'median|dz-true|', round(float(np.median(abs(a - b))), 3),
                  'p90', round(float(np.percentile(abs(a - b), 90)), 3),
                  'submaps', p[0]['submap'], p[-1]['submap'], '/', len(poses))


if __name__ == '__main__':
    main(*sys.argv[1:])
