"""Replay `--relocalize-anywhere` of a stored session against the sessions of a store, in line.

  anywhere_replay.py QUERY_STORE QUERY_ID STORE COUNT OUT.jsonl [--beyond N ...] [--label TEXT]
                     [--slowdown S]

The queries are the stored keyframes of session QUERY_ID of QUERY_STORE; the map is the first COUNT sessions of
STORE that are anchored. Every keyframe due (the intervals and the backing off of `StartupRelocalization`) is
searched until two searches agree. With --slowdown S a search ends S times its seconds later in data
time, as on the worker of `live --realtime`. A line per N: the seconds to the anchor, the session in
the store there (4 x 4), the matches on the way and the seconds the searches took.
"""
import argparse
import json
from pathlib import Path
import sys
import time

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))


def main():
    from anywhere_diagnosis import apart, queries
    from lidarslam import _core, relocalization
    from lidarslam.height_check import submap_poses
    from lidarslam.relocalization import (_agrees, ANYWHERE_DESCRIPTOR_GATE, ANYWHERE_INTERVAL_SEC,
                                          ANYWHERE_MAX_INTERVAL_SEC, StartupRelocalization)
    from lidarslam.store import Store
    from spires_ape import submap_stamps
    parser = argparse.ArgumentParser()
    parser.add_argument('query_store')
    parser.add_argument('query')
    parser.add_argument('store')
    parser.add_argument('count', type=int)
    parser.add_argument('out')
    parser.add_argument('--beyond', nargs='+', type=int, default=[0, 3])
    parser.add_argument('--label', default='')
    parser.add_argument('--slowdown', type=float, default=0.)
    parser.add_argument('--all', type=float, metavar='SECONDS',
                        help='log every match of this much data instead of stopping at the anchor')
    parser.add_argument('--level', type=float, nargs=9, help='a rotation applied to the session first')
    parser.add_argument('--level-map', type=float, nargs=9, help='and one applied to the whole store')
    args = parser.parse_args()
    source, store = Store.open(args.query_store), Store.open(args.store)
    directory = str(source.session_dir(args.query))
    # As the session saw them: not placed in its store, so with the tilt its odometry started with.
    local = np.array(_core.store_submap_poses([directory], [np.eye(4)], [[]])[0])
    if args.level:
        # Without that tilt against the map: the heading stays, the anchor is another one.
        turn = np.array(args.level, dtype=float).reshape(3, 3)
        local = np.array([np.block([[turn, np.zeros((3, 1))], [np.zeros((1, 3)), 1.]]) @ pose for pose in local])
    stamps = submap_stamps(directory)
    entry = next(e for e in source.sessions if e['id'] == args.query)
    placed = None
    if Path(args.query_store).resolve() == Path(args.store).resolve() and 'store_from_session' in entry:
        placed = submap_poses([directory], [np.asarray(entry['store_from_session'])])[0]
    entries = store.map_sessions[:args.count]
    if Path(args.query_store).resolve() == Path(args.store).resolve():
        entries = [e for e in entries if e['id'] < args.query]
    whole = np.eye(4)
    if args.level_map:
        whole[:3, :3] = np.reshape(args.level_map, (3, 3))
        read = relocalization.tracked_poses
        relocalization.tracked_poses = lambda path: [whole @ pose for pose in read(path)]
        placed = None if placed is None else whole @ placed
    matcher = StartupRelocalization(
        [(str(store.session_dir(e['id'])), whole @ np.asarray(e.get('store_from_session', np.eye(4))))
         for e in entries], None, anywhere=True).matcher
    for beyond in args.beyond:
        interval, due, candidate, pending, found = ANYWHERE_INTERVAL_SEC, -np.inf, None, None, []
        took, anchor, off = [], None, None
        for index, points, frame in queries(directory, local):
            stamp = float(stamps[index])
            if args.all and stamp - float(stamps[0]) > args.all:
                break
            if pending is None:
                if stamp < due:
                    continue
                began = time.perf_counter()
                match = matcher.match_anywhere(points, beyond)
                took.append(time.perf_counter() - began)
                gated = match is None and matcher.rank_anywhere(points, 1)[0][0] <= ANYWHERE_DESCRIPTOR_GATE
                session = None if match is None else np.asarray(match[1]) @ np.linalg.inv(frame)
                pending = (stamp + args.slowdown * took[-1], stamp, session, gated, index)
                if args.slowdown:
                    continue
            if stamp < pending[0]:
                continue
            _, searched, session, gated, at = pending
            pending = None
            if session is not None:
                interval = ANYWHERE_INTERVAL_SEC
                found.append([round(searched - float(stamps[0]), 1), np.round(session, 4).tolist()])
                if args.all:
                    distance = matcher.rank_anywhere(points, 1)[0][0] if at == index else None
                    found[-1] += [distance, np.round(local[at][:3, 3], 2).tolist()]
                    if placed is not None:
                        found[-1] += [*apart(session @ local[at], placed[at])]
                    due = searched + interval
                    continue
                if candidate is not None and _agrees(candidate, session, .5, 2.):
                    anchor = stamp
                    if placed is not None:
                        # Across and in heading, from where the store holds that keyframe now.
                        here = session @ local[at]
                        off = [round(float(np.hypot(*(here - placed[at])[:2, 3])), 3), apart(here, placed[at])[1]]
                    break
                candidate = session
            elif gated:
                interval = min(2 * interval, ANYWHERE_MAX_INTERVAL_SEC)
            due = searched + interval
        row = {'label': args.label, 'beyond': beyond, 'level': bool(args.level), 'slowdown': args.slowdown,
               'anchor_after_s': None if anchor is None else round(anchor - float(stamps[0]), 1),
               'off_m_deg': off, 'data_s': round(float(stamps[-1] - stamps[0]), 1), 'searches': len(took),
               'search_s_median': round(float(np.median(took)), 3), 'search_s_max': round(max(took), 2),
               'search_s_total': round(sum(took), 1), 'found': found}
        with open(args.out, 'a') as out:
            out.write(json.dumps(row) + '\n')
        print(json.dumps({key: value for key, value in row.items() if key != 'found'}), len(found), flush=True)


if __name__ == '__main__':
    main()
