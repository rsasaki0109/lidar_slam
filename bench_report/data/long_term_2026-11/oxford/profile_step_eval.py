"""Score the bound on how fast a height profile changes where little ground is compared (roadmap, "A
bound on how fast the height profile changes").

  profile_step_eval.py STORE GT_DIR OUT.json KIND SEQUENCE ...   (as ground_share_eval.py)

Every anchored update is corrected from its anchor transform (correct(), then fit_profile()) without
the bound (PROFILE_MAX_STEP_M infinite) and with it, on one reading of the ground.
"""
import json
from pathlib import Path
import sys
import tempfile

import numpy as np

from ground_share_eval import submap_stamps, truth_at, umeyama


def rms(error):
    return round(float(np.sqrt(np.mean(error ** 2))), 4)


def main(store_path, gt_dir, out, kind, *sequences):
    from lidarslam import height_check as h
    from lidarslam.store import Store
    bound = h.PROFILE_MAX_STEP_M
    store = Store.open(store_path)
    aligned = {str(p): t for p, t in store._aligned_sessions()}
    before, fit, rows = [], None, []
    for entry, sequence in zip(store.sessions, sequences):
        directory = str(store.session_dir(entry['id']))
        inside, truth = truth_at(kind, gt_dir, sequence, submap_stamps(directory))
        if fit is None:
            placed = h.submap_poses([directory], [aligned[directory]])[0][inside, :3, 3]
            fit = umeyama(placed, truth)
            rows.append({'sequence': sequence, 'first': True,
                         'vertical_fit_rmse_m': rms((placed @ fit[0].T + fit[1] - truth)[:, 2])})
        elif directory not in aligned:
            rows.append({'sequence': sequence, 'anchored': False})
            continue
        else:
            anchor = np.asarray(entry.get('store_from_session_uncorrected',
                                          entry['store_from_session']), dtype=float)
            with tempfile.TemporaryDirectory() as tmp:
                for f in Path(directory).iterdir():
                    if f.name != 'store_submap_poses.npy':
                        (Path(tmp) / f.name).symlink_to(f.resolve())
                stored = h.StoredGround(before)
                transform = h.correct(before, tmp, anchor, stored)['store_from_session']
                poses = h.submap_poses([p for p, _ in before] + [tmp],
                                       [t for _, t in before] + [transform])
                ground = h.ground_reference(before, tmp, transform, stored)
            ground = None if ground is None else (ground, poses[-1])
            reference = np.concatenate([p[:, :3, 3] for p in poses[:-1]])
            xyz = poses[-1][:, :3, 3]
            compared, _ = h._differences(h.HeightReference(reference), xyz, ground)
            row = {'sequence': sequence, 'anchored': True, 'compared_submaps': len(compared)}
            offsets = {}
            for name, step in (('uncorrected', None), ('without', np.inf), ('with', bound)):
                h.PROFILE_MAX_STEP_M = step
                profile = None if step is None or len(compared) < h.SHORT_OVERLAP else (
                    h.fit_profile(reference, xyz, ground))
                offsets[name] = np.zeros(len(xyz)) if profile is None else profile['offsets']
                lowered = xyz - np.outer(offsets[name], [0.0, 0.0, 1.0])
                row[f'{name}_vertical_rmse_m'] = rms((lowered[inside] @ fit[0].T + fit[1] - truth)[:, 2])
            row['largest_change_m'] = round(float(np.abs(offsets['with'] - offsets['without']).max()), 4)
            rows.append(row)
        if directory in aligned:
            before.append((directory, aligned[directory]))
    Path(out).write_text(json.dumps(rows, indent=1) + '\n')
    for row in rows:
        print(json.dumps(row), flush=True)


if __name__ == '__main__':
    main(*sys.argv[1:])
