"""Where `--relocalize-anywhere` fails on Oxford Spires: per stored keyframe of session K, searched for in
the sessions before it (its own windows are the queries, as `live` describes them).

  anywhere_diagnosis.py STORE GT_DIR OUT.jsonl K SEQUENCE ... [--every 2]

The true pose is the one the store holds, or by the ground truth if the session did not anchor. A line
per keyframe: `gap_m` to the nearest stored keyframe, `seeds` (the 8 closest stored keyframes in Scan
Context: distance, metres and degrees of the start from the truth, metres of the verified pose from
it, or None), `from_truth` (metres, or None if the registration from the true pose is refused).
"""
import argparse
import json
from pathlib import Path
import sys

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
SECTORS = 60


def level(pose):
    """The pose with its heading only."""
    yaw = np.arctan2(pose[1, 0], pose[0, 0])
    result = np.eye(4)
    result[:2, :2] = [[np.cos(yaw), -np.sin(yaw)], [np.sin(yaw), np.cos(yaw)]]
    result[:3, 3] = pose[:3, 3]
    return result


def apart(a, b):
    yaw = np.arctan2(a[1, 0], a[0, 0]) - np.arctan2(b[1, 0], b[0, 0])
    return (round(float(np.linalg.norm(a[:3, 3] - b[:3, 3])), 2),
            round(float(abs(np.degrees(np.arctan2(np.sin(yaw), np.cos(yaw))))), 1))


def queries(directory, local, every=1):
    """Every stored keyframe of a session as `live` searches for it: index, points, level frame."""
    from lidarslam.relocalization import unpack_window
    with np.load(Path(directory) / 'keyframe_windows.npz', allow_pickle=False) as windows:
        for index in sorted(int(name) for name in windows.files)[::every]:
            frame = level(local[index])
            turn = (np.linalg.inv(frame) @ local[index])[:3, :3]
            yield index, (unpack_window(windows[str(index)]) @ turn.T).astype('f4'), frame


def main():
    from lidarslam import _core
    from lidarslam.height_check import submap_poses
    from lidarslam.relocalization import StartupRelocalization
    from lidarslam.store import Store
    from spires_ape import collect, submap_stamps, transform
    from store_ape import umeyama
    parser = argparse.ArgumentParser()
    parser.add_argument('store')
    parser.add_argument('gt')
    parser.add_argument('out')
    parser.add_argument('k', type=int)
    parser.add_argument('sequences', nargs='+')
    parser.add_argument('--every', type=int, default=2)
    args = parser.parse_args()
    store = Store.open(args.store)
    entry = store.sessions[args.k]
    anchored = {e['id'] for e in store.map_sessions}
    before = [e for e in store.sessions[:args.k] if e['id'] in anchored]
    directory = str(store.session_dir(entry['id']))
    local = np.array(_core.store_submap_poses([directory], [np.eye(4)], [[]])[0])  # as it saw them
    if entry['id'] in anchored:
        true = submap_poses([directory], [np.asarray(entry['store_from_session'])])[0]
    else:
        data = collect(store, args.gt, args.sequences)
        own = data.pop(entry['id'])
        rotation, offset = transform({name: data[name] for name in data if name in anchored})
        own_r, own_t = umeyama(own['store'], own['truth'])
        placed = np.eye(4)
        placed[:3, :3] = rotation.T @ own_r
        placed[:3, 3] = rotation.T @ (own_t - offset)
        true = placed @ local
    matcher = StartupRelocalization(
        [(str(store.session_dir(e['id'])), np.asarray(e.get('store_from_session', np.eye(4)))) for e in before],
        None, anywhere=True).matcher
    frames = [level(np.asarray(p)) for s in matcher.session_poses() for p in s]
    at = np.array([f[:3, 3] for f in frames])
    stamps = submap_stamps(directory)
    with open(args.out, 'w') as out:
        for index, points, frame in queries(directory, local, args.every):
            pose = true[index] @ np.linalg.inv(local[index]) @ frame
            row = {'index': index, 't': round(float(stamps[index] - stamps[0]), 1),
                   'gap_m': round(float(np.linalg.norm(at - pose[:3, 3], axis=1).min()), 2), 'seeds': []}
            for distance, reference, shift in matcher.rank_anywhere(points, 8):
                turned = np.eye(4)
                angle = shift * 2 * np.pi / SECTORS
                turned[:2, :2] = [[np.cos(angle), -np.sin(angle)], [np.sin(angle), np.cos(angle)]]
                start = frames[reference] @ turned
                found = matcher.match_with_reference(points, start)
                row['seeds'].append([round(distance, 3), *apart(start, pose),
                                     None if found is None else apart(np.asarray(found[1]), pose)[0]])
            found = matcher.match_with_reference(points, pose)
            row['from_truth'] = None if found is None else apart(np.asarray(found[1]), pose)[0]
            out.write(json.dumps(row) + '\n')
            out.flush()


if __name__ == '__main__':
    main()
