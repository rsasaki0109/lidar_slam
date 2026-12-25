"""Score the ground share floor (preregistered, roadmap "Ground comparisons that see little of the
stored ground").

  ground_share_eval.py STORE GT_DIR OUT.json KIND SEQUENCE ...

One SEQUENCE per store session. KIND spires: GT_DIR/<sequence>/gt-tum.txt; nclt: GT_DIR/<day>.npy
(utime, x, y, z). Every anchored update is corrected from its anchor transform against the
sessions before it as committed, with GROUND_MIN_SHARE 0 and as it is in height_check.
"""
import json
from pathlib import Path
import sys
import tempfile

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE.parent / 'lifelong' / 'accuracy')]
from spires_ape import submap_stamps  # noqa: E402
from store_ape import umeyama  # noqa: E402


def truth_at(kind, gt_dir, sequence, stamps):
    if kind == 'nclt':
        gt = np.load(Path(gt_dir) / f'{sequence}.npy')
        gt = np.c_[gt[:, 0] * 1e-6, gt[:, 1:4]]
    else:
        gt = np.loadtxt(Path(gt_dir) / sequence / 'gt-tum.txt', comments='#')
    gt = gt[np.argsort(gt[:, 0])]
    inside = (stamps >= gt[0, 0]) & (stamps <= gt[-1, 0])
    return inside, np.stack([np.interp(stamps[inside], gt[:, 0], gt[:, c]) for c in (1, 2, 3)], 1)


def place(height_check, aligned, session, transform, share):
    """The update's positions after correct() and profile() with the share floor."""
    height_check.GROUND_MIN_SHARE = share
    with tempfile.TemporaryDirectory() as directory:
        for f in Path(session).iterdir():
            if f.name != 'store_submap_poses.npy':
                (Path(directory) / f.name).symlink_to(f.resolve())
        stored = height_check.StoredGround(aligned)
        tilt = height_check.correct(aligned, directory, transform, stored)
        profile = height_check.profile(aligned, directory, tilt['store_from_session'], stored)
        ground = height_check.ground_reference(aligned, directory, transform, stored)
        poses = height_check.submap_poses([directory], [tilt['store_from_session']])[0]
    keep = ('corrected', 'offset_only', 'roll_deg', 'pitch_deg', 'compared_submaps',
            'max_abs_offset_m', 'short_overlap')
    return poses[:, :3, 3], {'ground_submaps': 0 if ground is None else len(ground),
                             'tilt': {k: tilt[k] for k in keep if k in tilt},
                             'profile': {k: profile[k] for k in keep if k in profile}}


def main(store_path, gt_dir, out, kind, *sequences):
    from lidarslam import height_check
    from lidarslam.store import Store
    floor = height_check.GROUND_MIN_SHARE
    store = Store.open(store_path)
    sessions = store.sessions
    aligned = dict(store._aligned_sessions())
    rmse = lambda e: round(float(np.sqrt(np.mean(np.sum(e ** 2, axis=1)))), 4)  # noqa: E731
    before, rows, fit = [], [], None
    for entry, sequence in zip(sessions, sequences):
        directory = str(store.session_dir(entry['id']))
        inside, truth = truth_at(kind, gt_dir, sequence, submap_stamps(directory))
        if fit is None:
            placed = height_check.submap_poses([directory], [aligned[directory]])[0][inside, :3, 3]
            fit = umeyama(placed, truth)
            rows.append({'sequence': sequence, 'first': True,
                         'fit_rmse_m': rmse(placed @ fit[0].T + fit[1] - truth)})
        elif directory not in aligned:
            rows.append({'sequence': sequence, 'anchored': False})
            continue
        else:
            anchor = np.asarray(entry.get('store_from_session_uncorrected',
                                          entry['store_from_session']), dtype=float)
            row, positions = {'sequence': sequence, 'anchored': True}, {}
            for name, share in (('without', 0.0), ('with', floor)):
                positions[name], info = place(height_check, before, directory, anchor, share)
                error = positions[name][inside] @ fit[0].T + fit[1] - truth
                row[name] = {'vertical_rmse_m': rmse(error[:, 2:]),
                             'horizontal_rmse_m': rmse(error[:, :2]), **info}
            row['largest_change_m'] = round(float(np.abs(
                positions['with'][:, 2] - positions['without'][:, 2]).max()), 4)
            rows.append(row)
        before.append((directory, aligned[directory]))
    with open(out, 'w') as handle:
        json.dump(rows, handle, indent=1)
        handle.write('\n')
    for row in rows:
        print(json.dumps(row))


if __name__ == '__main__':
    main(*sys.argv[1:])
