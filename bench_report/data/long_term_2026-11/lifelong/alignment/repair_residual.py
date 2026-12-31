"""How far the repair of a displaced session leaves it from where it was committed (post hoc).

  repair_residual.py STORE REPAIR_DIR [K ...]    (repair_eval.py's output)
"""
import json
from pathlib import Path
import sys

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))


def main():
    from lidarslam.height_check import submap_poses
    from lidarslam.store import Store
    from repair import taken_round
    store = Store.open(sys.argv[1])
    entries = store.map_sessions
    placed = submap_poses([store.session_dir(e['id']) for e in entries],
                          [e.get('store_from_session', np.eye(4)) for e in entries])
    for path in sorted(Path(sys.argv[2]).glob('*.json')):
        r = json.loads(path.read_text())
        if sys.argv[3:] and str(r['k']) not in sys.argv[3:]:
            continue
        poses = np.load(path.with_suffix('.npz'))['poses'][taken_round(r['cells'])]
        old = placed[r['k']]
        off = poses[:, :3, 3] - old[:, :3, 3]
        turn = np.einsum('nji,njk->nik', old[:, :3, :3], poses[:, :3, :3])
        angle = np.degrees(np.arccos(np.clip((np.trace(turn, axis1=1, axis2=2) - 1) / 2, -1, 1)))
        print(r['k'], r['variant'], *(
            f'{name} median {np.median(v):.2f} p95 {np.percentile(v, 95):.2f}' for name, v in (
                ('across m', np.hypot(off[:, 0], off[:, 1])), ('height m', abs(off[:, 2])),
                ('turned deg', angle))), sep='  ')


if __name__ == '__main__':
    main()
