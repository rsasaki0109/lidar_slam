"""Is it the acceptance or the alignment? The poses other methods find with every gate removed.

At the last submap of each drive, for its nearest candidate: the pose of each method, whatever it
thinks of it, against the truth.

  python without_gates.py --families crossing backside --seeds 100-114 > without_gates.jsonl
"""

from __future__ import annotations

import argparse
import json
import multiprocessing

import numpy as np

import run
import sim


def job(work):
    import kiss_matcher
    import small_gicp
    family, seed = work
    drive = sim.make_drive(family, seed)
    query = len(drive.truth) - 1
    index = run.candidates(drive, query)[0]
    target = run.around(drive, index, query, run.WINDOW)
    source = range(query, query - run.WINDOW, -1)
    a, b = run.cloud(drive, target, 0.1), run.cloud(drive, source, 0.1)
    poses, inliers = {'odometry': np.eye(4)}, 0
    for name, reach in (('gicp_0.5m', 0.5), ('gicp_2m', 2.0), ('gicp_5m', 5.0)):
        poses[name] = small_gicp.align(a, b, downsampling_resolution=0.2, max_iterations=100,
                                       max_correspondence_distance=reach).T_target_source
    matcher = kiss_matcher.KISSMatcher(kiss_matcher.KISSMatcherConfig(0.3))
    solution = matcher.estimate(b.astype(np.float32), a.astype(np.float32))
    inliers = matcher.get_num_final_inliers()
    init = np.eye(4)
    init[:3, :3], init[:3, 3] = solution.rotation, np.ravel(solution.translation)
    poses['kiss'] = init
    fine, _ = run._vgicp(a, b, init)
    poses['kiss_vgicp'] = init if fine is None else fine
    out = {'family': family, 'seed': seed, 'pair': [index, query],
           'overlap': round(sim.true_overlap(drive, target, source), 3), 'kiss_inliers': inliers}
    for name, t in poses.items():
        relative = np.linalg.inv(drive.odometry[index]) @ t @ drive.odometry[query]
        out[name] = [round(x, 3) for x in run.pose_error(relative, drive.truth, index, query)]
    return out


def main():
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('--families', nargs='+', default=['crossing', 'backside'])
    parser.add_argument('--seeds', default='100-114')
    args = parser.parse_args()
    first, last = (int(x) for x in args.seeds.split('-'))
    work = [(f, s) for f in args.families for s in range(first, last + 1)]
    with multiprocessing.get_context('spawn').Pool(4) as pool:
        for row in pool.imap(job, work):
            print(json.dumps(row), flush=True)


if __name__ == '__main__':
    main()
