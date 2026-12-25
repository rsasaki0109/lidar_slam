"""What fit_profile gets for every anchored update of a store, and the true height error it should
remove (for trying profile fits on data already used; roadmap "A bound on how fast ...").

  profile_inputs.py STORE GT_DIR OUT.npz KIND SEQUENCE ...   (as ground_share_eval.py)

Per update k: d_k, i_k (height differences and their submaps after correct()), e_k (height error of
every submap after correct(), z up, NaN outside the ground truth).
"""
from pathlib import Path
import sys
import tempfile

import numpy as np

from ground_share_eval import submap_stamps, truth_at, umeyama


def main(store_path, gt_dir, out, kind, *sequences):
    from lidarslam import height_check as h
    from lidarslam.store import Store
    store = Store.open(store_path)
    aligned = {str(p): t for p, t in store._aligned_sessions()}
    before, fit, result = [], None, {}
    for entry, sequence in zip(store.sessions, sequences):
        directory = str(store.session_dir(entry['id']))
        inside, truth = truth_at(kind, gt_dir, sequence, submap_stamps(directory))
        if fit is None:
            fit = umeyama(h.submap_poses([directory], [aligned[directory]])[0][inside, :3, 3], truth)
        elif directory in aligned:
            anchor = np.asarray(entry.get('store_from_session_uncorrected',
                                          entry['store_from_session']), dtype=float)
            with tempfile.TemporaryDirectory() as tmp:
                for f in Path(directory).iterdir():
                    if f.name != 'store_submap_poses.npy':
                        (Path(tmp) / f.name).symlink_to(f.resolve())
                stored = h.StoredGround(before)
                tilt = h.correct(before, tmp, anchor, stored)
                transform = tilt['store_from_session']
                poses = h.submap_poses([p for p, _ in before] + [tmp], [t for _, t in before] + [transform])
                ground = h.ground_reference(before, tmp, transform, stored)
            reference = np.concatenate([p[:, :3, 3] for p in poses[:-1]])
            d, i = h._differences(h.HeightReference(reference), poses[-1][:, :3, 3],
                                  None if ground is None else (ground, poses[-1]))
            error = np.full(len(poses[-1]), np.nan)
            error[inside] = np.sign(fit[0][2, 2]) * (
                poses[-1][inside, :3, 3] @ fit[0].T + fit[1] - truth)[:, 2]
            result.update({f'd_{sequence}': d, f'i_{sequence}': i, f'e_{sequence}': error})
        if directory in aligned:
            before.append((directory, aligned[directory]))
    np.savez_compressed(out, **result)
    print(out, [k[2:] for k in result if k[0] == 'e'])


if __name__ == '__main__':
    main(*sys.argv[1:])
