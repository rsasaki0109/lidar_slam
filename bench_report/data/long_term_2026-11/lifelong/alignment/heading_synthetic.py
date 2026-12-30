"""What the pose graph of the repair does to the heading, with registrations that are exact.

  heading_synthetic.py STORE K    (needs the store only for a session's path)

The placement of session K is the truth. It is displaced by 3 m (bend, drift of repair_eval.py) and
solved with every fifth submap observed at the truth, three times: each time from the last result
('chained', as the repair does) or always with the motion between neighbours of the start ('start').
"""
from pathlib import Path
import sys

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE.parent / 'accuracy'))


def error(poses, truth):
    across = np.hypot(*(poses - truth)[:, :2, 3].T)
    turn = np.einsum('nji,njk->nik', truth[:, :3, :3], poses[:, :3, :3])
    yaw = np.abs(np.degrees(np.arctan2(turn[:, 1, 0], turn[:, 0, 0])))
    return (f'across {np.median(across):.3f} (max {across.max():.3f}) m, '
            f'heading {np.median(yaw):.2f} (max {yaw.max():.2f}) deg')


def main():
    from lidarslam.height_check import submap_poses
    from lidarslam.store import Store
    from reopt_loo import _matcher
    from repair_eval import displaced
    store, k = Store.open(sys.argv[1]), int(sys.argv[2])
    entry = store.map_sessions[k]
    directory = str(store.session_dir(entry['id']))
    transform = np.asarray(entry.get('store_from_session', np.eye(4)), dtype=float)
    truth = submap_poses([directory], [transform])[0]
    matcher = _matcher(directory, transform)
    seen = [(i, None, truth[i]) for i in range(0, len(truth), 5)]

    def solve(poses):
        return np.array(matcher.optimize_tracking(list(poses), np.eye(4), seen)[0])
    for variant in ('bend3', 'drift3'):
        start = displaced(truth, k, variant)
        poses = start
        for _ in range(3):
            poses = solve(poses)
        print(f'{variant}: before {error(start, truth)}')
        print(f'  chained {error(poses, truth)}')
        print(f'  start   {error(solve(start), truth)}')


if __name__ == '__main__':
    main()
