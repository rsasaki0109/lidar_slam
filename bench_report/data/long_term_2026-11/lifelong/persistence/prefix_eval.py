"""Score persistence layers of a lifelong store with sessions they have not seen (preregistered,
roadmap "A persistent layer from the votes of all sessions").

  prefix_eval.py STORE votes VOTES.npz                      the votes of all sessions (once)
  prefix_eval.py STORE score VOTES.npz OUT.jsonl K [K ...]  score with each session K

For judge K the map is that of sessions 0..K-1: their points less the removals decided by then. The
votes are those of sessions 0..K-1. Session K's own change evidence, from its live scans, then
decides the map's voxels: seen through (2) or standing (1); others are not scored, nor is a voxel
seen through with a surface of K within 0.3 m of it (shifted, not gone). For every
layer: G, the share of the decided voxels it holds that K sees through; S, the share of the
standing voxels of the live map it keeps. No ground truth is read.
"""
from __future__ import annotations

import json
import sys
from pathlib import Path

import numpy as np

SHARES = (0.3, 0.5, 0.7)
LATEST = (0, 5)


def store_votes(store, path):
    from lidarslam.persistence import votes
    np.savez(path, **votes(store))


def decided_voxels(store, sessions, judge):
    """Keys of the live voxels of ``sessions`` (those before ``judge``), and masks of those the
    judge sees through and those it sees standing."""
    from lidarslam import _core
    from lidarslam.map_changes import EVIDENCE_FILE, removal_masks
    from lidarslam.map_edits import _keys

    dirs, extra = store._session_args(sessions, removed=removal_masks(store, sessions))
    points = _core.store_points(dirs, **extra)
    keys = _keys(points['voxel'])
    kept = points['state'] == 0
    del points
    with np.load(store.session_dir(judge['id']) / EVIDENCE_FILE, allow_pickle=False) as saved:
        rows = saved['rows']
        index = {entry['id']: i for i, entry in enumerate(sessions)}
        references = np.array([index[name] for name in saved['references'].tolist()])
    live = np.unique(keys[kept])
    marked = {}
    for decision in (1, 2):
        chosen = rows[rows[:, 8] == decision]
        masks = _core.RemovedVoxels(len(sessions))
        for reference in np.unique(chosen[:, 0]):
            masks.suppress(int(references[reference]),
                           np.ascontiguousarray(chosen[chosen[:, 0] == reference][:, 1:5]))
        state = _core.store_points(dirs, **{**extra, 'removed': masks})['state']
        marked[decision] = np.isin(live, np.unique(keys[kept & (state == 1)]), assume_unique=True)
    # Several stored voxels can fall in one store-frame voxel: it stands if one of them does.
    return live, marked[2] & ~marked[1], marked[1]


def layers(occupied, free):
    """Which voxels each layer keeps."""
    from lidarslam.persistence import TRANSIENT, _count, classify
    keep = {'live': np.ones(len(occupied), dtype=bool),
            # The baseline without free space: seen by two sessions.
            'support2': _count(occupied) >= 2}
    for share in SHARES:
        for latest in LATEST:
            keep[f'share{share}_latest{latest}'] = \
                classify(occupied, free, share, latest) != TRANSIENT
    return keep


def score(store, counted, k):
    sessions = store.map_sessions
    if not sessions[k].get('map_change_evidence'):
        return {'k': k, 'skipped': 'no change evidence'}
    live, through, standing = decided_voxels(store, sessions[:k], sessions[k])
    at = np.searchsorted(counted['keys'], live)
    if not np.array_equal(counted['keys'][at], live):
        raise ValueError('the votes are not of this store')
    # The judge's own points, where its occupied vote is.
    shifted = through & ((counted['occupied'][at] >> np.uint64(k)) & np.uint64(1)).astype(bool)
    through &= ~shifted
    before = np.uint64((1 << k) - 1)
    keep = layers(counted['occupied'][at] & before, counted['free'][at] & before)
    row = {'k': k, 'live_voxels': int(len(live)), 'gone': int(through.sum()),
           'shifted': int(shifted.sum()),
           'standing': int(standing.sum()), 'layers': {}}
    for name, kept in keep.items():
        gone, stays = int((kept & through).sum()), int((kept & standing).sum())
        row['layers'][name] = {'voxels': int(kept.sum()), 'G': round(gone / (gone + stays), 5),
                               'S': round(stays / max(1, int(standing.sum())), 5)}
    return row


def main():
    from lidarslam.store import Store
    store = Store.open(sys.argv[1])
    if sys.argv[2] == 'votes':
        store_votes(store, sys.argv[3])
        return
    with np.load(sys.argv[3]) as saved:
        counted = {name: saved[name] for name in saved.files}
    for k in map(int, sys.argv[5:]):
        row = score(store, counted, k)
        with Path(sys.argv[4]).open('a', encoding='utf-8') as out:
            out.write(json.dumps(row) + '\n')
        print(json.dumps(row), flush=True)


if __name__ == '__main__':
    main()
