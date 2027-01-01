"""Volumes of a simulated site, with and without the steep squares, where the surveys saw it
(roadmap, "Volumes on sides too steep for a core").

  score_seen.py POINTS_PREFIX FRAME.npz OUT.json   (arguments and ``world`` as for score.py)

Per change, heap and pit: true and measured volume on all 0.5 m squares, and on those where both
surveys have at least MIN_POINTS points ("seen"). "without" leaves ``steep_squares`` out, which
is the method before the change.
"""
import json
import sys

import numpy as np
import world

from lidarslam import displacement as dp


def main(prefix, frame, out):
    frame = np.load(frame)
    rot, shift = frame['R'], frame['t']
    x = world.X0 + (np.arange(world.NX) + .5) * world.CELL
    y = world.Y0 + (np.arange(world.NY) + .5) * world.CELL
    rows = []
    for k in range(world.STAGES - 1):
        clouds = [np.load(f'{prefix}_000{i}.npy').astype(float) for i in (k, k + 1)]
        result = dp.displacement(*clouds, steep_sides=True)
        count = []
        for cloud in clouds:
            keys = np.floor(dp._voxel(cloud, dp.POINT_LEAF_M)[:, :2] / dp.CORE_SPACING_M).astype(int)
            square, n = np.unique(keys, axis=0, return_counts=True)
            count.append({tuple(q) for q in square[n >= dp.MIN_POINTS].tolist()})
        seen = count[0] & count[1]
        squares = {'with': dp.volume_squares(result)}
        result.pop('steep_squares')
        squares['without'] = dp.volume_squares(result)
        for name, (x0, y0, x1, y1) in world.REGION.items():
            i, j = (x > x0) & (x < x1), (y > y0) & (y < y1)
            gx, gy = np.meshgrid(x[i], y[j], indexing='ij')
            rise = (world.HM[k + 1].astype(float) - world.HM[k])[np.ix_(i, j)].ravel()
            plan = (np.c_[gx.ravel(), gy.ravel(), np.zeros(rise.size)] - shift) @ rot
            keys = np.floor(plan[:, :2] / dp.CORE_SPACING_M).astype(int)
            square, index = np.unique(keys, axis=0, return_inverse=True)
            true = np.bincount(index.ravel(), rise * world.CELL ** 2)
            names = [tuple(q) for q in square.tolist()]
            mask = np.array([q in seen for q in names])
            row = {'change': f'{k}->{k + 1}', 'name': name, 'true_all': true.sum(),
                   'true_seen': true[mask].sum()}
            for which, volume in squares.items():
                value = np.array([volume.get(q, 0.) for q in names]) * dp.CORE_SPACING_M ** 2
                row[f'{which}_all'], row[f'{which}_seen'] = value.sum(), value[mask].sum()
            rows.append(row)
    for name in world.REGION:
        mine = [r for r in rows if r['name'] == name]
        rows.append({'change': 'total', 'name': name,
                     **{q: sum(r[q] for r in mine) for q in mine[0] if q not in ('change', 'name')}})
    rows = [{q: round(float(v), 2) if not isinstance(v, str) else v for q, v in r.items()} for r in rows]
    for r in rows:
        print(r)
    with open(out, 'w') as handle:
        json.dump(rows, handle, indent=1)
        handle.write('\n')


if __name__ == '__main__':
    main(*sys.argv[1:])
