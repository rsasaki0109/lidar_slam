#!/usr/bin/env python3
"""Render a ROS 2 closed-loop run (sim_bridge.py output) as an animated GIF.

Each frame is one snapshot of lidarslam_active's coverage grid (every 5 s of the run): unknown
cells light gray, free white, occupied dark; over it the true path (orange) and the SLAM's
odometry path (blue) up to that time, the robot, and the time, coverage and distance. The grid
is in the odometry frame, which starts at the true start pose, so the true path is drawn in the
same frame.

  python3 render_run_gif.py RUN_DIR --out run.gif
"""

from __future__ import annotations

import argparse
import csv
import json
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw, ImageFont

SURFACE = (255, 255, 255)
UNKNOWN = (230, 230, 230)
OCCUPIED = (77, 77, 77)
TEXT = (25, 25, 25)
TEXT_SECONDARY = (102, 102, 102)
SLAM = (37, 125, 224)  # categorical slot 1
TRUTH = (244, 114, 48)  # categorical slot 2
SCALE = 6  # pixels per grid cell (0.5 m)
MARGIN = 12
HEADER = 54


def load_frames(path: Path) -> list[dict]:
    """Return frames.csv rows with numeric fields."""
    with open(path, encoding='utf-8') as f:
        rows = list(csv.DictReader(f))
    out = []
    for r in rows:
        out.append({'t': float(r['t']), 'tx': float(r['truth_x']), 'ty': float(r['truth_y']),
                    'ex': float(r['est_x']), 'ey': float(r['est_y']),
                    'coverage': float(r['coverage'])})
    return out


def main(argv: list[str] | None = None) -> int:
    """Write the GIF."""
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('run', type=Path)
    parser.add_argument('--out', type=Path, required=True)
    parser.add_argument('--frame-ms', type=int, default=120)
    args = parser.parse_args(argv)

    data = np.load(args.run / 'snapshots.npz')
    meta = data['meta']
    frames = load_frames(args.run / 'frames.csv')
    metrics = json.loads((args.run / 'metrics.json').read_text(encoding='utf-8'))
    if len(meta) == 0:
        raise SystemExit('no snapshots')

    # One canvas covering every snapshot's grid (the grid grows as the robot explores).
    res = float(meta[0, 3])
    x_lo = float(meta[:, 1].min())
    y_lo = float(meta[:, 2].min())
    x_hi = float((meta[:, 1] + meta[:, 4] * res).max())
    y_hi = float((meta[:, 2] + meta[:, 5] * res).max())
    cols = int(round((x_hi - x_lo) / res))
    rows = int(round((y_hi - y_lo) / res))
    width = cols * SCALE + 2 * MARGIN
    height = rows * SCALE + 2 * MARGIN + HEADER
    font = ImageFont.load_default()

    def pixel(x: float, y: float) -> tuple[float, float]:
        return (MARGIN + (x - x_lo) / res * SCALE,
                HEADER + MARGIN + (y_hi - y) / res * SCALE)

    images = []
    for i, (t, x0, y0, _, w, h) in enumerate(meta):
        w, h = int(w), int(h)
        cells = data[f'cells{i}'].reshape(h, w)
        rgb = np.empty((h, w, 3), np.uint8)
        rgb[:] = SURFACE
        rgb[cells < 0] = UNKNOWN
        rgb[cells >= 50] = OCCUPIED
        tile = Image.fromarray(rgb[::-1]).resize((w * SCALE, h * SCALE), Image.NEAREST)
        img = Image.new('RGB', (width, height), SURFACE)
        canvas = Image.new('RGB', (cols * SCALE, rows * SCALE), UNKNOWN)
        ox = int(round((x0 - x_lo) / res)) * SCALE
        oy = int(round((y_hi - (y0 + h * res)) / res)) * SCALE
        canvas.paste(tile, (ox, oy))
        img.paste(canvas, (MARGIN, HEADER + MARGIN))
        draw = ImageDraw.Draw(img)
        upto = [f for f in frames if f['t'] <= t]
        if len(upto) > 1:
            draw.line([pixel(f['tx'], f['ty']) for f in upto], fill=TRUTH, width=2)
            est = [pixel(f['ex'], f['ey']) for f in upto if np.isfinite(f['ex'])]
            if len(est) > 1:
                draw.line(est, fill=SLAM, width=2)
            px, py = pixel(upto[-1]['tx'], upto[-1]['ty'])
            draw.ellipse([px - 5, py - 5, px + 5, py + 5], fill=SURFACE, outline=TEXT, width=2)
        last = upto[-1] if upto else {'coverage': 0.0}
        draw.text((MARGIN, 8), f't = {t:4.0f} s   coverage {last["coverage"] * 100:4.1f} %',
                  fill=TEXT, font=font)
        draw.text((MARGIN, 24), 'ROS 2: RKO-LIO + graph_based_slam + lidarslam_active '
                  f'({metrics["world"]}, seed {metrics["seed"]})', fill=TEXT_SECONDARY,
                  font=font)
        lx = width - MARGIN - 170
        for k, (label, color) in enumerate((('true path', TRUTH), ('SLAM odometry', SLAM))):
            y = 10 + 16 * k
            draw.line([(lx, y + 5), (lx + 22, y + 5)], fill=color, width=3)
            draw.text((lx + 28, y), label, fill=TEXT, font=font)
        images.append(img)
    end = images[-1]
    draw = ImageDraw.Draw(end)
    ate = metrics.get('final_map_ate_rmse_m')
    draw.text((MARGIN, 40), f'end: {metrics["end"]}, final map ATE '
              f'{ate if ate is not None else "n/a"} m, {metrics["distance_m"]:.0f} m driven',
              fill=TEXT, font=font)
    images += [end] * 12  # hold the last frame
    args.out.parent.mkdir(parents=True, exist_ok=True)
    images[0].save(args.out, save_all=True, append_images=images[1:], duration=args.frame_ms,
                   loop=0, optimize=True)
    print(f'{args.out}: {len(images)} frames, {width}x{height}')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
