"""Volumes of flat patches and of growing heaps and pits, injected into a real pair of sessions
(roadmap, "Volumes on slopes").

  slope_volume_check.py FROM.npy TO.npy OUT.json [REPORT.json [DEGREES [steep]]]

FROM and TO are two sessions' store-frame points. At bare ground (volume_check.py's rule) three runs
are compared with the pair as recorded: 8 flat patches as in volume_check.py; and 4 heaps and 4 pits
that are already there in FROM and larger in TO (truncated cones: 4 m radius and 1.0 m high in FROM,
1.8 m high in TO, sides at 25 degrees; points move vertically, so nothing else changes). The
estimated volume is the method's within 1 m of the changed area, less that of the reference run (FROM's heap
in both); the true volume is integrated from the shapes. With REPORT, an earlier output, the places
are taken from it, so that two versions of the method are compared at the same ones; DEGREES is the
slope of the sides, 25 by default; ``steep`` measures with ``steep_sides``.
"""
import json
import sys

import numpy as np

from volume_check import BARE, HALF, HEIGHTS, SPACING, bare, coverage

SLOPE = np.tan(np.radians(float(sys.argv[5]) if len(sys.argv) > 5 else 25.0))
FROM_M, TO_M, TOP_M = 1.0, 1.8, 1.0


def cone(points, centre, height):
    """Height of a truncated cone (top radius TOP_M) at the points' plan positions."""
    r = np.linalg.norm(points[:, :2] - centre[:2], axis=1)
    return np.clip(height - SLOPE * np.maximum(r - TOP_M, 0.0), 0.0, None)


def cone_volume(height):
    return np.pi * height / 3 * (TOP_M ** 2 + TOP_M * (TOP_M + height / SLOPE)
                                 + (TOP_M + height / SLOPE) ** 2)


def total(result, d, centre, reach, square):
    volume = 0.0
    for (sx, sy), value in d.volume_squares(result).items():
        dx = (sx + 0.5) * d.CORE_SPACING_M - centre[0]
        dy = (sy + 0.5) * d.CORE_SPACING_M - centre[1]
        if (max(abs(dx), abs(dy)) if square else np.hypot(dx, dy)) <= reach:
            volume += value * d.CORE_SPACING_M ** 2
    return volume


def main() -> int:
    from functools import partial
    from lidarslam import displacement as d
    measure = partial(d.displacement, steep_sides=True) if 'steep' in sys.argv[6:] else d.displacement
    a, b = (np.load(p).astype(np.float64) for p in sys.argv[1:3])
    base = measure(a, b)
    up = np.where(base['normals'][:, 2] > d.UP_Z)[0]
    centres = []
    if len(sys.argv) > 4:
        with open(sys.argv[4]) as handle:
            centres = [np.array(c) for c in json.load(handle)['centres']]
        up = up[:0]
    for i in np.random.default_rng(0).permutation(up):
        c = base['cores'][i]
        if (all(np.linalg.norm(c[:2] - o[:2]) >= SPACING for o in centres) and
                coverage(base, d, c) >= 0.8 and bare(a, c) >= BARE and bare(b, c) >= BARE):
            centres.append(c)
        if len(centres) == len(HEIGHTS):
            break
    rows = []
    moved = b.copy()
    for c, h in zip(centres, HEIGHTS):
        near = np.max(np.abs(moved[:, :2] - c[:2]), axis=1) <= HALF
        moved[near & (np.abs(moved[:, 2] - c[2]) <= 0.5), 2] += h
    flat = measure(a, moved)
    for c, h in zip(centres, HEIGHTS):
        rows.append(('flat', h, (2 * HALF) ** 2 * h, total(flat, d, c, HALF + 1, True)
                     - total(base, d, c, HALF + 1, True)))
    a1, b0, b1 = a.copy(), b.copy(), b.copy()
    signs = [1, -1] * 4
    for c, sign in zip(centres, signs):
        for cloud, height in ((a1, FROM_M), (b0, FROM_M), (b1, TO_M)):
            source = a if cloud is a1 else b
            ground = np.abs(source[:, 2] - c[2]) <= 0.7
            cloud[ground, 2] += sign * cone(source[ground], c, height)
    before, after = measure(a1, b0), measure(a1, b1)
    reach = TOP_M + TO_M / SLOPE + 1
    for c, sign in zip(centres, signs):
        rows.append(('heap' if sign > 0 else 'pit', sign * (TO_M - FROM_M),
                     sign * (cone_volume(TO_M) - cone_volume(FROM_M)),
                     total(after, d, c, reach, False) - total(before, d, c, reach, False)))
    totals = list(d.volume_squares(base).values())
    area = d.CORE_SPACING_M ** 2
    report = {'centres': [[float(v) for v in c] for c in centres],
              'median_lod_m': round(float(np.median(base['lod'])), 4),
              'registration_m': round(base['registration'], 4),
              'pair_fill_cut_m3': [round(sum(v for v in totals if v > 0) * area, 1),
                                   round(sum(v for v in totals if v < 0) * area, 1)],
              'patches': [{'kind': k, 'height_m': h, 'true_m3': round(t, 2), 'estimated_m3': round(e, 2),
                           'error_share': round(e / t - 1, 3)} for k, h, t, e in rows]}
    with open(sys.argv[3], 'w') as handle:
        json.dump(report, handle, indent=1)
        handle.write('\n')
    print(sys.argv[3], 'lod', report['median_lod_m'], *(
        f"{p['kind']}{p['height_m']:+.2f}:{100 * p['error_share']:+.0f}%" for p in report['patches']))
    return 0


if __name__ == '__main__':
    sys.exit(main())
