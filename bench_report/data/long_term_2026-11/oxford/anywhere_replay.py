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
    from anywhere_diagnosis import queries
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
    args = parser.parse_args()
    source, store = Store.open(args.query_store), Store.open(args.store)
    directory = str(source.session_dir(args.query))
    local = submap_poses([directory], [np.eye(4)])[0]
    stamps = submap_stamps(directory)
    entries = store.map_sessions[:args.count]
    matcher = StartupRelocalization(
        [(str(store.session_dir(e['id'])), np.asarray(e.get('store_from_session', np.eye(4)))) for e in entries],
        None, anywhere=True).matcher
    for beyond in args.beyond:
        interval, due, candidate, pending, found = ANYWHERE_INTERVAL_SEC, -np.inf, None, None, []
        took, anchor = [], None
        for index, points, frame in queries(directory, local):
            stamp = float(stamps[index])
            if pending is None:
                if stamp < due:
                    continue
                began = time.perf_counter()
                match = matcher.match_anywhere(points, beyond)
                took.append(time.perf_counter() - began)
                gated = match is None and matcher.rank_anywhere(points, 1)[0][0] <= ANYWHERE_DESCRIPTOR_GATE
                session = None if match is None else np.asarray(match[1]) @ np.linalg.inv(frame)
                pending = (stamp + args.slowdown * took[-1], stamp, session, gated)
                if args.slowdown:
                    continue
            if stamp < pending[0]:
                continue
            _, searched, session, gated = pending
            pending = None
            if session is not None:
                interval = ANYWHERE_INTERVAL_SEC
                found.append([round(searched - float(stamps[0]), 1), np.round(session, 4).tolist()])
                if candidate is not None and _agrees(candidate, session, .5, 2.):
                    anchor = stamp
                    break
                candidate = session
            elif gated:
                interval = min(2 * interval, ANYWHERE_MAX_INTERVAL_SEC)
            due = searched + interval
        row = {'label': args.label, 'beyond': beyond, 'slowdown': args.slowdown,
               'anchor_after_s': None if anchor is None else round(anchor - float(stamps[0]), 1),
               'data_s': round(float(stamps[-1] - stamps[0]), 1), 'searches': len(took),
               'search_s_median': round(float(np.median(took)), 3), 'search_s_max': round(max(took), 2),
               'search_s_total': round(sum(took), 1), 'found': found}
        with open(args.out, 'a') as out:
            out.write(json.dumps(row) + '\n')
        print(json.dumps({key: value for key, value in row.items() if key != 'found'}), len(found), flush=True)


if __name__ == '__main__':
    main()
