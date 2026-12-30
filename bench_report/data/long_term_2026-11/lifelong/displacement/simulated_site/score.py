"""Volumes of a simulated site's heap and pit against their true ones (roadmap, "Volumes on slopes").

  score.py POINTS_PREFIX FRAME.npz OUT.json   (with the site's world module as world.py on the path)

POINTS_PREFIX_000<k>.npy: the store-frame points of survey k; FRAME.npz: R, t from the store to the
site, fitted on the first survey's true path.
"""
import json
import sys

import numpy as np
import world

from lidarslam import displacement as dp


def main(prefix, frame, out):
    frame = np.load(frame)
    truth, rows = world.truth(), []
    for k in range(world.STAGES - 1):
        result = dp.displacement(*(np.load(f'{prefix}_000{i}.npy').astype(float) for i in (k, k + 1)))
        squares = dp.volume_squares(result)
        plan = (np.array([[x * .5 + .25, y * .5 + .25, 0] for x, y in squares]) @ frame['R'].T
                + frame['t'])[:, :2]
        volume = np.array(list(squares.values())) * dp.CORE_SPACING_M ** 2
        for name, (x0, y0, x1, y1) in world.REGION.items():
            inside = ((plan > [x0, y0]) & (plan < [x1, y1])).all(1)
            rows.append({'change': f'{k}->{k + 1}', 'name': name,
                         'true_m3': round(truth[name][k + 1] - truth[name][k], 1),
                         'measured_m3': round(float(volume[inside].sum()), 1),
                         'median_lod_m': round(float(np.median(result['lod'])), 4)})
            print(rows[-1], flush=True)
    for name in world.REGION:
        mine = [r for r in rows if r['name'] == name]
        rows.append({'change': 'total', 'name': name, 'true_m3': round(truth[name][-1], 1),
                     'measured_m3': round(sum(r['measured_m3'] for r in mine), 1)})
        print(rows[-1])
    with open(out, 'w') as handle:
        json.dump(rows, handle, indent=1)
        handle.write('\n')


if __name__ == '__main__':
    main(*sys.argv[1:])
