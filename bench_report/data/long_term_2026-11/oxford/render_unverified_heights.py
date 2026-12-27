"""Animate an update whose height profile rests on hardly any shared ground (docs/long-term-maps.md).

  render_unverified_heights.py CASE STORE GT_DIR OUT.mp4     CASE: keble05 or nclt0526

Left: the stored map from above and the update. Right: the update's height error against ground
truth without and with the height profile. Yellow: the stretch `live` warns about. Also writes
OUT.gif. Needs matplotlib and ffmpeg.
"""
from pathlib import Path
import subprocess
import sys
import tempfile

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

from ground_share_eval import submap_stamps, truth_at, umeyama  # noqa: E402

INK, MUTED, WITHOUT, WITH, WARNED = '#191919', '#666666', '#257de0', '#f47230', '#f2a600'
FPS = 25
KEBLE = '2024-03-12-keble-college-0'
CASES = {
    'keble05': {
        'kind': 'spires', 'sequences': [KEBLE + n for n in '2345'], 'update': 3, 'thin': 60,
        'title': 'Oxford Spires, Keble 05: the height profile made a correct update worse',
        'captions': ('A new session (black) on the stored map (grey): heights agree',
                     'It leaves the map. A sliver of shared ground reads wrong and lifts it by up to 1.2 m',
                     'Back on the map, heights agree again'),
        'ylim': (-.3, 1.55), 'ticks': np.arange(-.2, 1.41, .2), 'note_y': 1.05},
    'nclt0526': {
        'kind': 'nclt', 'sequences': ['2012-01-22', '2012-05-26'], 'update': 1, 'thin': 40,
        'title': 'NCLT 2012-05-26: the same warning, but here the height profile helped',
        'captions': ('A new session (black) on the stored map (grey): it starts about 0.5 m too low',
                     'Little shared ground, but what there is brings it closer to the true height',
                     'After the stretch the profile changes little'),
        'ylim': (-1., .62), 'ticks': np.arange(-.8, .41, .2), 'note_y': -.5},
}


def load(case, store_path, gt_dir):
    """Stored points, the update's path, its height errors without and with the profile, and the
    reported stretch."""
    from lidarslam import _core, height_check as h
    from lidarslam.store import Store
    store = Store.open(store_path)
    aligned = {str(p): np.asarray(t, float) for p, t in store._aligned_sessions()}
    directories = [str(store.session_dir(e['id'])) for e in store.sessions]
    before = [(d, aligned[d]) for d in directories[:case['update']] if d in aligned]
    first, update = directories[0], directories[case['update']]
    inside, truth = truth_at(case['kind'], gt_dir, case['sequences'][0], submap_stamps(first))
    r, t = umeyama(h.submap_poses([first], [aligned[first]])[0][inside, :3, 3], truth)[:2]
    inside, truth = truth_at(case['kind'], gt_dir, case['sequences'][case['update']],
                             submap_stamps(update))
    errors = []
    with tempfile.TemporaryDirectory() as tmp:
        for f in Path(update).iterdir():
            if f.name != 'store_submap_poses.npy':
                (Path(tmp) / f.name).symlink_to(f.resolve())
        paths = [h.submap_poses([tmp], [aligned[update]])[0][:, :3, 3]]
        stretch, = h.profile(before, tmp, aligned[update])['unverified_stretches']
        paths.append(h.submap_poses([tmp], [aligned[update]])[0][:, :3, 3])
    for path in paths:
        error = np.full(len(path), np.nan)
        error[inside] = np.sign(r[2, 2]) * (path[inside] @ r.T + t - truth)[:, 2]  # z up
        errors.append(error)
    points = []
    _core.store_point_chunks([d for d, _ in before],
                             lambda chunk: points.append(chunk['xyz'][::case['thin']].copy()),
                             transforms=[t for _, t in before],
                             optimized_poses=[h.tracked_poses(d) for d, _ in before])
    return (np.concatenate(points), paths[1], *errors,
            stretch['first_submap'], stretch['last_submap'])


def main(name, store_path, gt_dir, out):
    case = CASES[name]
    points, path, without, with_, lo, hi = load(case, store_path, gt_dir)
    n = len(path)

    def rmse(error):
        return float(np.sqrt(np.nanmean(error[lo:hi + 1] ** 2)))

    fig = plt.figure(figsize=(12.8, 7.2), dpi=100, facecolor='white')
    fig.text(.035, .945, case['title'], size=20, color=INK, va='center')
    caption = fig.text(.035, .895, '', size=14, color=MUTED, va='center')
    top = fig.add_axes([.02, .05, .45, .8])
    top.set_aspect('equal')
    top.axis('off')
    centre = (path[:, :2].min(0) + path[:, :2].max(0)) / 2
    half = np.ptp(path[:, :2], 0).max() / 2 + 14
    shown = points[(np.abs(points[:, :2] - centre) < half).all(1)]
    top.scatter(shown[:, 0], shown[:, 1], s=.35, c='#b0b4b9', lw=0)
    x0, y0 = centre - half
    top.set_xlim(x0, x0 + 2 * half)
    top.set_ylim(y0, y0 + 2 * half)
    top.text(.02, .985, 'Map from above', transform=top.transAxes, size=13, color=MUTED, va='top')
    top.plot([x0 + 4, x0 + 24], [y0 + 4] * 2, color=INK, lw=3)
    top.text(x0 + 14, y0 + 7, '20 m', ha='center', size=12, color=INK)
    warned, = top.plot([], [], color=WARNED, lw=9, alpha=.75, solid_capstyle='round')
    trail, = top.plot([], [], color=INK, lw=2)
    dot, = top.plot([], [], 'o', ms=12, mfc=INK, mec='white', mew=2)
    ax = fig.add_axes([.555, .12, .41, .62])
    ax.set_xlim(0, n + 8)
    ax.set_ylim(*case['ylim'])
    ax.set_yticks(case['ticks'])
    for side in ('top', 'right', 'left'):
        ax.spines[side].set_visible(False)
    ax.spines['bottom'].set_color('#cccccc')
    ax.grid(axis='y', color='#ececec', lw=1)
    ax.set_axisbelow(True)
    ax.tick_params(colors=MUTED, labelsize=12, length=0)
    ax.axhline(0, color='#999999', lw=1)
    ax.set_title('Height error against ground truth (m)', loc='left', size=14, color=INK, pad=34)
    ax.set_xlabel('submap along the session', size=12, color=MUTED)
    lines = [ax.plot([], [], color=c, lw=2.2, label=label)[0] for c, label in (
        (WITHOUT, 'without height profile'), (WITH, 'with it (default)'))]
    ends = [ax.plot([], [], 'o', ms=9, mfc=c, mec='white', mew=2)[0] for c in (WITHOUT, WITH)]
    ax.legend(loc='lower left', bbox_to_anchor=(-.02, 1.), ncol=2, frameon=False, fontsize=12.5,
              labelcolor=INK, handlelength=1.4, columnspacing=1.4)
    band = ax.axvspan(lo, lo, color=WARNED, alpha=.16, lw=0)
    band_text = ax.text((lo + hi) / 2, case['ylim'][1] - .03, '', ha='center', va='top', size=12.5,
                        color=INK)
    note = ax.text(n * .985, case['note_y'], '', ha='right', va='top', size=13, color=INK,
                   linespacing=1.6)

    def frame(i, done=False):
        trail.set_data(path[:i + 1, 0], path[:i + 1, 1])
        dot.set_data([path[i, 0]], [path[i, 1]])
        for line, end, error in zip(lines, ends, (without, with_)):
            line.set_data(np.arange(i + 1), error[:i + 1])
            end.set_data([i], [error[i]])
        if i >= lo:
            j = min(i, hi)
            warned.set_data(path[lo:j + 1, 0], path[lo:j + 1, 1])
            band.set_width(j - lo)
        if i >= (lo + hi) / 2:
            band_text.set_text('hardly any\nshared ground')
        caption.set_text(case['captions'][int(i >= lo) + int(i > hi)])
        if done:
            caption.set_text('Yellow: `live` warns that the height here is not verified. '
                             'The warning does not change the map')
            note.set_text(f'RMSE in the yellow stretch\nwithout {rmse(without):.2f} m\n'
                          f'with {rmse(with_):.2f} m')
        fig.canvas.draw()
        return bytes(fig.canvas.buffer_rgba())

    encoder = subprocess.Popen(
        ['ffmpeg', '-y', '-loglevel', 'error', '-f', 'rawvideo', '-pix_fmt', 'rgba', '-s', '1280x720',
         '-r', str(FPS), '-i', '-', '-c:v', 'libx264', '-pix_fmt', 'yuv420p', '-crf', '20',
         '-movflags', '+faststart', out], stdin=subprocess.PIPE)
    for a, b, count in ((0, lo, 90), (lo, hi, 130), (hi, n - 1, 75)):
        for i in np.linspace(a, b, count).astype(int):
            encoder.stdin.write(frame(i))
    last = frame(n - 1, done=True)
    for _ in range(5 * FPS):
        encoder.stdin.write(last)
    encoder.stdin.close()
    if encoder.wait():
        raise SystemExit('ffmpeg failed')
    subprocess.run(['ffmpeg', '-y', '-loglevel', 'error', '-i', out, '-vf',
                    'fps=10,scale=960:-1:flags=lanczos,split[a][b];[a]palettegen=max_colors=64[p];'
                    '[b][p]paletteuse=dither=none', str(Path(out).with_suffix('.gif'))], check=True)
    print(name, 'submaps', lo, hi, 'RMSE', round(rmse(without), 3), round(rmse(with_), 3))


if __name__ == '__main__':
    main(*sys.argv[1:])
