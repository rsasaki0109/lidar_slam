"""Which stretches of each stored update the height profile moved on hardly seen ground, and how far
off they are (roadmap, "Report the stretches moved on hardly seen ground").

  unverified_eval.py STORE GT_DIR OUT.json KIND SEQUENCE ...   (as ground_share_eval.py)
"""
import json
from pathlib import Path
import sys
import tempfile

import numpy as np

from ground_share_eval import submap_stamps, truth_at, umeyama


def rms(error):
    return round(float(np.sqrt(np.nanmean(error ** 2))), 3)


def main(store_path, gt_dir, out, kind, *sequences):
    from lidarslam import height_check as h
    from lidarslam.store import Store
    h.UNVERIFIED_SHIFT_M = 0.05  # list the small ones too, to see what the threshold leaves out
    store = Store.open(store_path)
    aligned = {str(p): t for p, t in store._aligned_sessions()}
    before, fit, rows = [], None, []
    for entry, sequence in zip(store.sessions, sequences):
        directory = str(store.session_dir(entry['id']))
        if directory not in aligned:
            continue
        inside, truth = truth_at(kind, gt_dir, sequence, submap_stamps(directory))
        if fit is None:
            fit = umeyama(h.submap_poses([directory], [aligned[directory]])[0][inside, :3, 3], truth)
        else:
            transform = np.asarray(entry['store_from_session'], dtype=float)
            errors = []
            with tempfile.TemporaryDirectory() as tmp:
                for f in Path(directory).iterdir():
                    if f.name != 'store_submap_poses.npy':
                        (Path(tmp) / f.name).symlink_to(f.resolve())
                plain = h.submap_poses([tmp], [transform])[0]
                result = h.profile(before, tmp, transform)
                for poses in (plain, h.submap_poses([tmp], [transform])[0]):
                    error = np.full(len(poses), np.nan)
                    error[inside] = np.sign(fit[0][2, 2]) * (
                        poses[inside, :3, 3] @ fit[0].T + fit[1] - truth)[:, 2]
                    errors.append(error)
            stretches = result.get('unverified_stretches', [])
            for s in stretches:
                part = slice(s['first_submap'], s['last_submap'] + 1)
                s['rmse_without_profile_m'], s['rmse_with_profile_m'] = (rms(e[part]) for e in errors)
            rows.append({'sequence': sequence, 'submaps': len(plain), 'stretches': stretches})
            print(json.dumps(rows[-1]), flush=True)
        before.append((directory, aligned[directory]))
    Path(out).write_text(json.dumps(rows, indent=1) + '\n')


if __name__ == '__main__':
    main(*sys.argv[1:])
