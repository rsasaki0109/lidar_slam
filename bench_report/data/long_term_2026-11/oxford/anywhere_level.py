"""What taking the tilt out would give: anywhere_replay.py with the sessions and the stores turned
upright by the ground truth, with an error of some degrees added to each.

  anywhere_level.py OXFORD_DIR OUT_DIR [--errors 0 1 2] [--jobs 3] [--elsewhere]
"""
import argparse
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import subprocess
import sys

import numpy as np
from scipy.spatial.transform import Rotation

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE.parent / 'lifelong' / 'accuracy')]
SITES = {
    'christ_church': [f'2024-03-18-christ-church-0{i}' for i in (1, 2, 3, 4)] + [
        f'2024-03-20-christ-church-0{i}' for i in (5, 6)],
    'keble': [f'2024-03-12-keble-college-0{i}' for i in (2, 3, 4, 5)],
    'blenheim': [f'2024-03-14-blenheim-palace-0{i}' for i in (1, 2, 5)],
    'observatory': [f'2024-03-13-observatory-quarter-0{i}' for i in (1, 2)]}


def upright(rotation):
    """The smallest rotation that makes a frame level, given the world from that frame."""
    return Rotation.align_vectors([[0, 0, 1]], [rotation.T @ [0, 0, 1]])[0]


def verticals(oxford, site):
    """World-from-frame rotation of the store and of each session."""
    from lidarslam import _core
    from lidarslam.store import Store
    from spires_ape import submap_stamps
    from store_ape import umeyama
    store = Store.open(oxford / site / 'store')
    world, placed = {}, {}
    for k, (entry, name) in enumerate(zip(store.sessions, SITES[site])):
        if 'store_from_session' in entry or k == 0:
            placed[k] = np.asarray(entry.get('store_from_session', np.eye(4)))[:3, :3]
        truth = oxford / 'gt' / name / 'gt-tum.txt'
        if truth.is_file():
            directory = str(store.session_dir(entry['id']))
            raw = np.array(_core.store_submap_poses([directory], [np.eye(4)], [[]])[0])
            stamps, gt = submap_stamps(directory), np.loadtxt(truth)
            inside = (stamps > gt[0, 0]) & (stamps < gt[-1, 0])
            target = np.stack([np.interp(stamps[inside], gt[:, 0], gt[:, c]) for c in (1, 2, 3)], 1)
            world[k] = umeyama(raw[inside, :3, 3], target)[0]
    first = next(k for k in world if k in placed)
    whole = world[first] @ placed[first].T
    return whole, {k: world.get(k, whole @ placed[k] if k in placed else None)
                   for k in range(len(store.sessions))}


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('oxford', type=Path)
    parser.add_argument('out', type=Path)
    parser.add_argument('--errors', type=float, nargs='+', default=[0., 1., 2.])
    parser.add_argument('--jobs', type=int, default=3)
    parser.add_argument('--elsewhere', action='store_true')
    args = parser.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)
    known = {site: verticals(args.oxford, site) for site in SITES}
    jobs = []
    for a in SITES:
        for b in SITES:
            if (a != b) != args.elsewhere:
                continue
            for k in range(0 if args.elsewhere else 1, len(SITES[a])):
                # A session before this one that did not anchor is not among those searched.
                count = 99 if args.elsewhere else k - (a == 'keble' and k > 2)
                for error in args.errors:
                    rng = np.random.default_rng([k, sorted(SITES).index(a)])
                    turns = []
                    for rotation in (known[a][1][k], known[b][0]):
                        angle = rng.uniform(0, 2 * np.pi)
                        wrong = Rotation.from_rotvec(np.radians(error) * np.array([np.cos(angle), np.sin(angle), 0]))
                        turns.append((wrong * upright(rotation)).as_matrix())
                    label = f'{a}_{k:04d}_in_{b}_{error:g}deg'
                    jobs.append([sys.executable, '-I', str(HERE / 'anywhere_replay.py'), str(args.oxford / a / 'store'),
                                 f'{k:04d}', str(args.oxford / b / 'store'), str(count),
                                 str(args.out / f'{label}.jsonl'), '--beyond', '0', '--label', label,
                                 '--level', *map(str, turns[0].ravel()), '--level-map', *map(str, turns[1].ravel())])

    def run(job):
        if not Path(job[7]).is_file():
            done = subprocess.run(job, capture_output=True, text=True)
            print(done.stdout.strip() or done.stderr[-500:], flush=True)

    with ThreadPoolExecutor(args.jobs) as pool:
        list(pool.map(run, jobs))


if __name__ == '__main__':
    main()
