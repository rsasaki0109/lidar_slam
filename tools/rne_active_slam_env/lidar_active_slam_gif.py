#!/usr/bin/env python3
"""GIF of LiDAR active SLAM: what the Mid-360 returns now, and the map the robot builds from it.

Input: a run_closed_loop.py run made with ``--dump DIR``. Left panel: the latest scans (the
last few frames, put in the current sensor frame by the odometry), seen from just behind and
above the sensor and coloured by range. Right panel: the explorer's grid as the robot holds it
(free dark blue, occupied white), the frontiers (orange), the goal it chose (pink) and its
path (yellow), the map points accumulated from the scans at the estimated poses (cyan) and
this frame's returns (bright). All of it is in the odometry frame: the robot's own view.

  lidar_active_slam_gif.py DUMP_DIR OUT.gif [--place room] [--size 480x360] [--ms 120]
      [--accumulate 4] [--hold 14]
"""

from __future__ import annotations

import argparse
import glob
import json
import math
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw, ImageFont

SENSOR_HEIGHT_M = 0.5  # run_closed_loop.py

parser = argparse.ArgumentParser()
parser.add_argument('dump', type=Path)
parser.add_argument('out', type=Path)
parser.add_argument('--place', default='room')
parser.add_argument('--size', default='480x360')
parser.add_argument('--ms', type=int, default=120)
parser.add_argument('--accumulate', type=int, help='scans shown on the left (10; 3 over 3DGS)')
parser.add_argument('--hold', type=int, default=14, help='frames held at the end')
parser.add_argument('--margin', type=float, default=0.8)
parser.add_argument('--splat-manifest', type=Path,
                    help='left panel over the photoreal 3DGS scene: render it with '
                    'rne_splat_render from the chase camera (needs --run)')
parser.add_argument('--run', type=Path, help="the run directory (its world.json's start)")
parser.add_argument('--every', type=int, default=1, help='draw every Nth dumped frame')
parser.add_argument('--cam', type=float, nargs=3, default=(1.9, 1.35, 28.0),
                    metavar=('BACK', 'UP', 'PITCH_DEG'), help='chase camera from the sensor')
parser.add_argument('--height-max', type=float, default=1.75,
                    help='points above this [m over the floor] are cut; the colour scale top')
parser.add_argument('--title', help='left panel title (default by mode)')
parser.add_argument('--place-label', help="right panel: what the coverage is of (--place)")
parser.add_argument('--mp4', type=Path,
                    help='also write an H.264 MP4 (full colour, 2x nearest upscale; needs ffmpeg)')
parser.add_argument('--crf', type=int, default=26, help='--mp4: x264 quality (lower: larger)')
parser.add_argument('--robot', choices=('jackal', 'go2', 'marker'), default='jackal',
                    help='jackal: Clearpath Jackal from its URDF (robots/jackal_description, '
                    'BSD-3-Clause) with the Mid-360 on a tower; go2: Unitree Go2 (RNE\'s '
                    'go2_description); marker: a disc')
parser.add_argument('--robot-dir', type=Path,
                    help='go2_description directory (default: the RNE checkout cargo uses)')
args = parser.parse_args()
if args.accumulate is None:
    args.accumulate = 3 if args.splat_manifest else 10
PW, PH = (int(v) for v in args.size.split('x'))
all_steps = [json.loads(line) for line in open(args.dump / 'steps.jsonl')]
steps = all_steps[::args.every]
for _i, _st in enumerate(steps):
    _st['_i'] = _i
FRAME_INDEX = {st['frame']: k for k, st in enumerate(all_steps)}

try:
    FONT = ImageFont.truetype('/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf', 16)
    SMALL = ImageFont.truetype('/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf', 13)
except OSError:
    FONT = SMALL = ImageFont.load_default()

ORANGE, PINK, YELLOW = (255, 150, 30), (255, 40, 200), (255, 225, 60)
CYAN, RED, WHITE, GREEN = (80, 210, 235), (235, 40, 40), (255, 255, 255), (120, 255, 140)
KEY_COLOURS = [PINK, RED, ORANGE, YELLOW, CYAN, WHITE, GREEN, (255, 200, 90)]


def turbo(x: np.ndarray) -> np.ndarray:
    """Google's Turbo colormap (polynomial fit), x in [0, 1] -> uint8 RGB."""
    x = np.clip(x, 0.0, 1.0)[:, None]
    c = np.array([[0.13572138, 4.61539260, -42.66032258, 132.13108234, -152.94239396, 59.28637943],
                  [0.09140261, 2.19418839, 4.84296658, -14.18503333, 4.27729857, 2.82956604],
                  [0.10667330, 12.64194608, -60.58204836, 110.36276771, -89.90310912,
                   27.34824973]])
    powers = np.hstack([x ** i for i in range(6)])
    return (np.clip(powers @ c.T, 0, 1) * 255).astype(np.uint8)


def pose_of(st: dict) -> tuple[float, float, float]:
    return tuple(st['est'])


def to_world(points: np.ndarray, pose: tuple[float, float, float]) -> np.ndarray:
    x, y, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    return np.stack([x + c * points[:, 0] - s * points[:, 1],
                     y + s * points[:, 0] + c * points[:, 1], points[:, 2]], 1)


def scan(frame: int) -> np.ndarray:
    return np.load(args.dump / f'scan_{frame:05d}.npy')


# ------------------------------------------------------------------ the robot model

ROBOT = None
JACKAL_WHEEL_R, JACKAL_TRACK = 0.098, 0.37559
if args.robot == 'jackal':
    from urdf_points import UrdfPoints
    jackal_dir = Path(__file__).resolve().parent / 'robots' / 'jackal_description'
    ROBOT = UrdfPoints(jackal_dir / 'jackal_mid360.urdf', jackal_dir, spacing=0.006)
elif args.robot == 'go2':
    from urdf_points import GO2_STAND_HEIGHT, UrdfPoints, go2_trot
    robot_dir = args.robot_dir or Path(sorted(glob.glob(
        str(Path.home() / '.cargo/git/checkouts/robotnativeengine-*/*/assets/robots/'
            'go2_description')))[-1])
    ROBOT = UrdfPoints(robot_dir / 'go2_description.rne.urdf', robot_dir, colours={
        'base': (205, 207, 212), 'hip': (60, 62, 68), 'thigh': (200, 202, 207),
        'calf': (52, 54, 60), 'foot': (30, 30, 32)})
    _p, _, _ = ROBOT.points(go2_trot(0.0, 0.0), np.eye(4))
    BASE_TOP = float(np.percentile(_p[np.hypot(_p[:, 0], _p[:, 1]) < 0.15, 2], 99))


def mount_points() -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """The Mid-360 (65 mm, 60 mm tall, centred on the sensor) on a post from the Go2's back."""
    pts, nrm, col = [], [], []
    base_z = -SENSOR_HEIGHT_M + GO2_STAND_HEIGHT + BASE_TOP

    def cylinder(r, z0, z1, colour, n=900):
        a = np.linspace(0, math.tau, 60, endpoint=False)
        z = np.linspace(z0, z1, max(2, n // 60))
        aa, zz = np.meshgrid(a, z)
        pts.append(np.stack([r * np.cos(aa).ravel(), r * np.sin(aa).ravel(), zz.ravel()], 1))
        nrm.append(np.stack([np.cos(aa).ravel(), np.sin(aa).ravel(), 0 * zz.ravel()], 1))
        col.append(np.tile(colour, (aa.size, 1)))
        rr, a2 = np.meshgrid(np.linspace(0, r, 8), a)
        pts.append(np.stack([rr.ravel() * np.cos(a2).ravel(), rr.ravel() * np.sin(a2).ravel(),
                             np.full(rr.size, z1)], 1))
        nrm.append(np.tile([0, 0, 1.0], (rr.size, 1)))
        col.append(np.tile(colour, (rr.size, 1)))
    cylinder(0.012, base_z, -0.03, (150, 152, 158))           # post
    cylinder(0.045, base_z, base_z + 0.008, (60, 62, 68))      # plate
    cylinder(0.033, -0.03, 0.005, (40, 42, 46))                # Mid-360 body
    cylinder(0.0335, 0.005, 0.022, (25, 60, 75))               # window
    cylinder(0.033, 0.022, 0.03, (40, 42, 46))                 # cap
    return np.concatenate(pts), np.concatenate(nrm), np.array(np.concatenate(col), float)


MOUNT = mount_points() if args.robot == 'go2' else None
gait = {'phase': 0.0, 'left': 0.0, 'right': 0.0}


def robot_points(st: dict) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """The robot and its Mid-360 in the sensor frame, moving with the commanded motion."""
    if args.robot == 'jackal':
        v, w = st.get('v') or 0.0, st.get('w') or 0.0
        gait['left'] += (v - w * JACKAL_TRACK / 2) / JACKAL_WHEEL_R * 0.1 * args.every
        gait['right'] += (v + w * JACKAL_TRACK / 2) / JACKAL_WHEEL_R * 0.1 * args.every
        base = np.eye(4)
        base[2, 3] = -0.4365  # base_link below the Mid-360 (jackal_mid360.urdf)
        return ROBOT.points({'front_left_wheel': gait['left'], 'rear_left_wheel': gait['left'],
                             'front_right_wheel': gait['right'],
                             'rear_right_wheel': gait['right']}, base)
    moving = abs(st.get('v') or 0.0) > 0.02 or abs(st.get('w') or 0.0) > 0.05
    gait['phase'] += (abs(st.get('v') or 0.0) / 0.22 + abs(st.get('w') or 0.0) * 1.2) * \
        math.pi * 0.1
    base = np.eye(4)
    base[2, 3] = -SENSOR_HEIGHT_M + GO2_STAND_HEIGHT
    p, n, c = ROBOT.points(go2_trot(gait['phase'], 1.0 if moving else 0.0), base)
    return (np.concatenate([p, MOUNT[0]]), np.concatenate([n, MOUNT[1]]),
            np.concatenate([c, MOUNT[2]]))


# ------------------------------------------------------------------ left: the LiDAR's view

CAM_BACK, CAM_UP, CAM_PITCH, HFOV = args.cam[0], args.cam[1], math.radians(args.cam[2]), \
    math.radians(90)
CEILING_CUT = args.height_max  # [m] above the floor: cut away, so the room reads from above
FOCAL = (PW / 2) / math.tan(HFOV / 2)
CAM_YAW = math.radians(30)  # the camera stands behind and to the robot's right


def view_yaw(xyz: np.ndarray) -> np.ndarray:
    """Rotate sensor-frame points so the chase camera looks from CAM_YAW to the side."""
    c, s = math.cos(-CAM_YAW), math.sin(-CAM_YAW)
    out = xyz.copy()
    out[:, 0], out[:, 1] = c * xyz[:, 0] - s * xyz[:, 1], s * xyz[:, 0] + c * xyz[:, 1]
    return out


# ------------------------------------------------------------------ the 3DGS background

SPLAT_SCALE = 2  # render at twice the panel size, then downsample


def left_pose(st: dict) -> tuple[float, float, float]:
    """The left panel's pose: the true one over the 3DGS scene (so scans sit on it)."""
    return tuple(st['truth']) if args.splat_manifest else pose_of(st)


def render_splats() -> Path | None:
    """Render the 3DGS scene from each step's chase camera (cached in DUMP/splat_render)."""
    if not args.splat_manifest:
        return None
    import subprocess
    from render_splat_run import RENDERER, Camera
    out = args.dump / 'splat_render'
    if out.is_dir() and len(list(out.glob('*.png'))) == len(steps):
        return out
    out.mkdir(exist_ok=True)
    sx, sy, sth = json.loads((args.run / 'world.json').read_text())['start']
    vfov = math.degrees(2 * math.atan(math.tan(HFOV / 2) * PH / PW))
    lines = []
    for st in steps:
        tx, ty, tyaw = st['truth']
        c, s = math.cos(sth), math.sin(sth)
        wx, wy = sx + c * tx - s * ty, sy + s * tx + c * ty
        a = sth + tyaw + CAM_YAW
        eye = [wx - CAM_BACK * math.cos(a), wy - CAM_BACK * math.sin(a),
               SENSOR_HEIGHT_M + CAM_UP]
        fwd = [math.cos(CAM_PITCH) * math.cos(a), math.cos(CAM_PITCH) * math.sin(a),
               -math.sin(CAM_PITCH)]
        lines.append(Camera(eye, [eye[i] + fwd[i] for i in range(3)], PW * SPLAT_SCALE,
                            PH * SPLAT_SCALE, vfov).rne_line())
    (out / 'poses.txt').write_text('\n'.join(lines) + '\n')
    subprocess.run([str(RENDERER), str(args.splat_manifest), str(out / 'poses.txt'), str(out),
                    str(PW * SPLAT_SCALE), str(PH * SPLAT_SCALE), str(vfov)], check=True)
    return out


SPLATS = None  # set after the steps are known (render_splats)


CENTRES = None  # Gaussian centres in the odometry frame, for the depth fallback


def centres() -> np.ndarray:
    """The splats' centres (simulator frame -> the run's start frame), loaded once."""
    global CENTRES
    if CENTRES is None:
        import tomllib
        spec = tomllib.loads(args.splat_manifest.read_text())
        ply = args.splat_manifest.parent / spec['ply_path']
        with open(ply, 'rb') as f:
            header = b''
            while not header.endswith(b'end_header\n'):
                header += f.readline()
            props = [ln.split()[-1] for ln in header.splitlines() if ln.startswith(b'property')]
            n = int([ln for ln in header.splitlines() if ln.startswith(b'element vertex')][0]
                    .split()[-1])
            d = np.frombuffer(f.read(n * 4 * len(props)), '<f4').reshape(n, len(props))
        # RNE y-up -> simulator z-up (identity manifest pose assumed: rotation 0, scale 1)
        world = np.stack([d[:, 0], -d[:, 2], d[:, 1]], 1).astype(np.float64)
        sx, sy, sth = json.loads((args.run / 'world.json').read_text())['start']
        c, s = math.cos(sth), math.sin(sth)
        dx, dy = world[:, 0] - sx, world[:, 1] - sy
        CENTRES = np.stack([c * dx + s * dy, -s * dx + c * dy, world[:, 2]], 1)
    return CENTRES


def centre_depth(st: dict) -> np.ndarray:
    """Depth along the view axis from the projected splat centres (inf: nothing there)."""
    from scipy import ndimage
    x, y, yaw = left_pose(st)
    p = centres()
    c, s = math.cos(yaw), math.sin(yaw)
    dx, dy = p[:, 0] - x, p[:, 1] - y
    q = view_yaw(np.stack([c * dx + s * dy, -s * dx + c * dy, p[:, 2] - SENSOR_HEIGHT_M], 1))
    cp, sp = math.cos(CAM_PITCH), math.sin(CAM_PITCH)
    cx, cz = q[:, 0] + CAM_BACK, q[:, 2] - CAM_UP
    d = cp * cx - sp * cz
    ok = d > 0.3
    u = (PW / 2 - FOCAL * q[ok, 1] / d[ok]).astype(int)
    v = (PH / 2 - FOCAL * (sp * cx[ok] + cp * cz[ok]) / d[ok]).astype(int)
    d = d[ok]
    inside = (u >= 0) & (u < PW) & (v >= 0) & (v < PH)
    depth = np.full((PH, PW), np.inf)
    np.minimum.at(depth, (v[inside], u[inside]), d[inside])
    return ndimage.minimum_filter(depth, size=5)


def splat_background(n: int, st: dict | None = None) -> tuple[np.ndarray, np.ndarray]:
    """(image, depth along the view axis) of step n, at the panel size."""
    img = Image.open(SPLATS / f'{n:05d}.png').convert('RGB').resize((PW, PH), Image.LANCZOS)
    depth = np.fromfile(SPLATS / f'{n:05d}.depth', '<f4').reshape(PH * SPLAT_SCALE,
                                                                  PW * SPLAT_SCALE)
    depth = depth.reshape(PH, SPLAT_SCALE, PW, SPLAT_SCALE).min(axis=(1, 3))
    img = np.asarray(img).copy()
    if st is not None and depth.min() >= 99.9:
        # The renderer gave no depth (it does not for some scenes): use the splat centres,
        # and paint a sky where nothing is.
        depth = centre_depth(st)
        sky = img.max(axis=2) < 8  # the renderer's background: no splat there
        depth[sky] = 1e6
        rows = np.linspace(0, 1, PH)[:, None]
        gradient = np.stack([150 + 60 * rows, 185 + 45 * rows, 225 + 25 * rows], 2)
        img[sky] = np.broadcast_to(gradient, (PH, PW, 3))[sky].astype(np.uint8)
    return img, depth


def lidar_view(st: dict, history: list[dict]) -> Image.Image:
    pose = left_pose(st)
    pts = []
    for old in history:
        w = to_world(scan(old['frame']), left_pose(old))
        # into the current sensor frame
        x, y, yaw = pose
        c, s = math.cos(yaw), math.sin(yaw)
        dx, dy = w[:, 0] - x, w[:, 1] - y
        pts.append(np.stack([c * dx + s * dy, -s * dx + c * dy, w[:, 2]], 1))
    p = np.concatenate(pts)
    height = p[:, 2] + SENSOR_HEIGHT_M
    p = p[height < CEILING_CUT]
    height = height[height < CEILING_CUT]
    # camera: behind and above the sensor, pitched down; looks along +x
    p = view_yaw(p)
    cx, cz = p[:, 0] + CAM_BACK, p[:, 2] - CAM_UP
    cp, sp = math.cos(CAM_PITCH), math.sin(CAM_PITCH)
    depth = cp * cx - sp * cz
    up = sp * cx + cp * cz
    ok = depth > 0.15
    u = PW / 2 - FOCAL * p[ok, 1] / depth[ok]
    v = PH / 2 - FOCAL * up[ok] / depth[ok]
    d, r = depth[ok], height[ok]
    colour = turbo(0.08 + 0.9 * np.clip(r / CEILING_CUT, 0, 1))
    is_robot = np.zeros(len(d), bool)
    if ROBOT is not None:
        # The robot joins the same depth buffer: Lambert shading, a light from the camera's
        # upper left.
        rp, rn, rc = robot_points(st)
        rp, rn = view_yaw(rp), view_yaw(rn)
        light = np.array([0.35, 0.45, 0.82])
        light /= np.linalg.norm(light)
        view = np.stack([-(rp[:, 0] + CAM_BACK), -rp[:, 1], CAM_UP - rp[:, 2]], 1)
        facing = np.sign(np.sum(rn * view, 1))  # STL normals may point either way
        shade = 0.55 + 0.75 * np.clip(np.sum(rn * light, 1) * np.where(facing < 0, -1, 1),
                                       0, 1)
        rcx, rcz = rp[:, 0] + CAM_BACK, rp[:, 2] - CAM_UP
        rd = cp * rcx - sp * rcz
        ru = PW / 2 - FOCAL * rp[:, 1] / rd
        rv = PH / 2 - FOCAL * (sp * rcx + cp * rcz) / rd
        u, v, d = np.concatenate([u, ru]), np.concatenate([v, rv]), np.concatenate([d, rd])
        colour = np.concatenate([colour, np.clip(rc * shade[:, None], 0, 255).astype(np.uint8)])
        is_robot = np.concatenate([is_robot, np.ones(len(rd), bool)])
    inside = (u >= 0) & (u < PW - 1) & (v >= 0) & (v < PH - 1)
    u, v, d, colour = u[inside].astype(int), v[inside].astype(int), d[inside], colour[inside]
    is_robot = is_robot[inside]
    if SPLATS is not None:  # hidden behind the Gaussians
        bg, bg_depth = splat_background(st['_i'], st)
        seen = d <= bg_depth[v, u] * 1.04 + 0.12
        u, v, d, colour, is_robot = u[seen], v[seen], d[seen], colour[seen], is_robot[seen]
    order = np.argsort(-d)  # far first, near overwrites
    u, v, d, colour, is_robot = u[order], v[order], d[order], colour[order], is_robot[order]
    if SPLATS is not None:
        img = bg
        shadow_only = True
    else:
        shadow_only = False
    img = img if shadow_only else np.zeros((PH, PW, 3), np.uint8)
    grad = np.linspace(10, 22, PH).astype(np.uint8)[:, None]
    if not shadow_only:
        img[:] = np.stack([grad, grad, grad + 4], 2)
    # A faint 1 m floor grid, fixed in the odometry frame: it shows the robot moving.
    gx, gy, gyaw = pose
    cg, sg = math.cos(gyaw), math.sin(gyaw)
    grid_img = Image.fromarray(img)
    gd = ImageDraw.Draw(grid_img)
    for k in range(-10, 11):
        for horiz in (True, False):
            t = np.linspace(-10, 10, 81)
            wx = (math.floor(gx) + k) * np.ones_like(t) if horiz else math.floor(gx) + t
            wy = math.floor(gy) + t if horiz else (math.floor(gy) + k) * np.ones_like(t)
            dx, dy = wx - gx, wy - gy
            q = view_yaw(np.stack([cg * dx + sg * dy, -sg * dx + cg * dy,
                                   np.full_like(t, -SENSOR_HEIGHT_M)], 1))
            qcx, qcz = q[:, 0] + CAM_BACK, q[:, 2] - CAM_UP
            qd = cp * qcx - sp * qcz
            keep = qd > 0.3
            if keep.sum() < 2:
                continue
            qu = PW / 2 - FOCAL * q[keep, 1] / qd[keep]
            qv = PH / 2 - FOCAL * (sp * qcx[keep] + cp * qcz[keep]) / qd[keep]
            if not shadow_only:
                gd.line(list(zip(qu, qv)), fill=(34, 37, 47), width=1)
    img = np.asarray(grid_img).copy()
    if ROBOT is not None:  # a soft shadow on the floor under the robot
        a = np.linspace(0, math.tau, 40)
        for k, alpha in ((1.0, 40), (0.75, 60), (0.5, 80)):
            rx_, ry_ = (0.33, 0.28) if args.robot == 'jackal' else (0.36, 0.2)
            fx, fy = rx_ * k * np.cos(a) - 0.02, ry_ * k * np.sin(a)
            fz = np.full_like(a, -SENSOR_HEIGHT_M)
            f3 = view_yaw(np.stack([fx, fy, fz], 1))
            fx, fy = f3[:, 0], f3[:, 1]
            ccx, ccz = fx + CAM_BACK, fz - CAM_UP
            dd = cp * ccx - sp * ccz
            su = PW / 2 - FOCAL * fy / dd
            sv = PH / 2 - FOCAL * (sp * ccx + cp * ccz) / dd
            shadow = Image.new('L', (PW, PH), 0)
            ImageDraw.Draw(shadow).polygon(list(zip(su, sv)), fill=alpha)
            m = np.asarray(shadow, dtype=np.float64)[:, :, None] / 255.0
            img[:] = (img * (1 - m) + np.array([2, 2, 4]) * m).astype(np.uint8)
    size = np.where(is_robot | (~shadow_only & (d < 5.0)), 2, 1)
    alpha = np.where(is_robot | ~shadow_only, 1.0, 0.85)[:, None]
    for du in range(2):
        for dv in range(2):
            m = (size > 1) | ((du == 0) & (dv == 0))
            img[v[m] + dv, u[m] + du] = (alpha[m] * colour[m] +
                                         (1 - alpha[m]) * img[v[m] + dv, u[m] + du]
                                         ).astype(np.uint8)
    out = Image.fromarray(img)
    draw = ImageDraw.Draw(out, 'RGBA')
    if ROBOT is None:  # a disc and a mast where the camera sees the robot
        def project(x, y, z):
            cx_, cz_ = x + CAM_BACK, z - CAM_UP
            dd, uu = cp * cx_ - sp * cz_, sp * cx_ + cp * cz_
            return PW / 2 - FOCAL * y / dd, PH / 2 - FOCAL * uu / dd
        base = [project(0.25 * math.cos(a), 0.25 * math.sin(a), -SENSOR_HEIGHT_M + 0.1)
                for a in np.linspace(0, math.tau, 24)]
        draw.polygon(base, fill=(40, 40, 46, 255), outline=(200, 200, 210, 255))
        mx, my = project(0, 0, -SENSOR_HEIGHT_M + 0.1)
        sx, sy = project(0, 0, 0)
        draw.line([(mx, my), (sx, sy)], fill=(200, 200, 210, 255), width=3)
        draw.ellipse([sx - 6, sy - 6, sx + 6, sy + 6], fill=(30, 30, 34, 255),
                     outline=CYAN + (255,), width=2)
    draw.rectangle([0, 0, PW, 50], fill=(10, 11, 15, 170))
    if shadow_only:
        draw.text((10, 8), args.title or 'simulated Mid-360 in a 3DGS capture', font=FONT,
                  fill=WHITE)
        draw.text((10, 30), f'LiDAR returns off the Gaussians, last {len(history)} scans  |  '
                  'no map, no goals', font=SMALL, fill=(210, 210, 210))
    else:
        draw.text((10, 8), 'robot LiDAR: no map, no goals', font=FONT, fill=WHITE)
        draw.text((10, 30), f'Mid-360, last {len(history)} scans, ceiling cut away, '
                  'colour = height', font=SMALL, fill=(210, 210, 210))
    if shadow_only:
        draw.rectangle([0, PH - 40, PW, PH], fill=(10, 11, 15, 150))
    draw.text((10, PH - 24), f"t = {st['t']:4.1f} s", font=SMALL, fill=(230, 230, 230))
    # range legend
    bar = turbo(0.08 + 0.9 * np.linspace(0, 1, 120))
    for i, c in enumerate(bar):
        draw.line([(PW - 140 + i, PH - 18), (PW - 140 + i, PH - 10)], fill=tuple(c) + (255,))
    draw.text((PW - 140, PH - 34), 'floor', font=SMALL, fill=(210, 210, 210))
    draw.text((PW - 52, PH - 34), f'{CEILING_CUT:.1f} m', font=SMALL, fill=(210, 210, 210))
    return out


# ------------------------------------------------------------------ right: the robot's map

grids = {}
for path in glob.glob(str(args.dump / 'grid_*.json')):
    frame = int(Path(path).stem[5:])
    meta = json.loads(Path(path).read_text())
    cells = np.fromfile(args.dump / f'grid_{frame:05d}.bin', dtype=np.uint8).reshape(
        meta['height'], meta['width'])
    grids[frame] = (meta, cells)
last_meta, last_cells = grids[max(grids)]
res = last_meta['resolution']
known = np.argwhere(last_cells > 0)
kx = (known[:, 1] + last_meta['x0'] + 0.5) * res
ky = (known[:, 0] + last_meta['y0'] + 0.5) * res
CX, CY = kx.mean(), ky.mean()
evals, evecs = np.linalg.eigh(np.cov(np.stack([kx - CX, ky - CY])))
ROT = -math.atan2(evecs[1, -1], evecs[0, -1])  # long axis to the panel's x


def rotate(x, y):
    c, s = math.cos(ROT), math.sin(ROT)
    x, y = np.asarray(x) - CX, np.asarray(y) - CY
    return c * x - s * y, s * x + c * y


rx_, ry_ = rotate(kx, ky)
X0, X1 = rx_.min() - args.margin, rx_.max() + args.margin
Y0, Y1 = ry_.min() - args.margin, ry_.max() + args.margin
TOP = 52  # room for the title
BOTTOM = 50
scale = min(PW / (X1 - X0), (PH - TOP - BOTTOM) / (Y1 - Y0))
OU = (PW - (X1 - X0) * scale) / 2
OV = TOP + (PH - TOP - BOTTOM - (Y1 - Y0) * scale) / 2


def px(x, y):
    x, y = rotate(x, y)
    return OU + (x - X0) * scale, OV + (Y1 - y) * scale


def frontiers(cells: np.ndarray) -> np.ndarray:
    free = cells == 1
    unknown = cells == 0
    near = np.zeros_like(unknown)
    near[1:, :] |= unknown[:-1, :]
    near[:-1, :] |= unknown[1:, :]
    near[:, 1:] |= unknown[:, :-1]
    near[:, :-1] |= unknown[:, 1:]
    return np.argwhere(free & near)


MAP_VOXEL = 0.04 if args.height_max < 3 else 0.15  # a room, or a town
map_keys: set = set()
map_pts: list = []


def add_to_map(st: dict) -> None:
    p = scan(st['frame'])
    keep = (p[:, 2] > -SENSOR_HEIGHT_M + 0.12) & (p[:, 2] < 1.3)  # not floor, not ceiling
    w = to_world(p[keep], pose_of(st))
    for k, q in zip(map(tuple, np.floor(w[:, :2] / MAP_VOXEL).astype(int)), w):
        if k not in map_keys:
            map_keys.add(k)
            map_pts.append(q[:2])


def map_view(st: dict, done: bool) -> Image.Image:
    panel = np.zeros((PH, PW, 3), np.uint8)
    panel[:] = (14, 15, 20)
    img = Image.fromarray(panel)
    draw = ImageDraw.Draw(img, 'RGBA')
    if st['grid'] in grids:
        meta, cells = grids[st['grid']]
        # The grid as an image, mapped into the panel with one affine transform (the inverse
        # of px: panel pixel -> grid column and row).
        lut = np.array([[14, 15, 20], [58, 66, 84], [225, 228, 235]], np.uint8)
        gimg = Image.fromarray(lut[np.clip(cells, 0, 2)])
        c, sn = math.cos(-ROT), math.sin(-ROT)
        # panel (u, v) -> rotated (xr, yr) -> world (x, y) -> (col, row)
        a_u, a_v, a_0 = 1 / scale, 0.0, X0 - OU / scale
        b_u, b_v, b_0 = 0.0, -1 / scale, Y1 + OV / scale
        xu, xv, x0_ = c * a_u - sn * b_u, c * a_v - sn * b_v, CX + c * a_0 - sn * b_0
        yu, yv, y0_ = sn * a_u + c * b_u, sn * a_v + c * b_v, CY + sn * a_0 + c * b_0
        coeffs = (xu / res, xv / res, x0_ / res - meta['x0'],
                  yu / res, yv / res, y0_ / res - meta['y0'])
        warped = gimg.transform((PW, PH), Image.AFFINE, coeffs, resample=Image.NEAREST,
                                fillcolor=(14, 15, 20))
        img.paste(warped)
        draw = ImageDraw.Draw(img, 'RGBA')
        for cy, cx in frontiers(cells):
            a, b = px((cx + meta['x0'] + 0.5) * res, (cy + meta['y0'] + 0.5) * res)
            draw.rectangle([a - 2, b - 2, a + 2, b + 2], fill=ORANGE + (255,))
    arr = np.asarray(img).copy()

    def blend(a, b, colour, alpha):
        a, b = np.asarray(a).astype(int), np.asarray(b).astype(int)
        ok = (a >= 0) & (a < PW) & (b >= 0) & (b < PH)
        arr[b[ok], a[ok]] = (alpha * np.array(colour) + (1 - alpha) * arr[b[ok], a[ok]]
                             ).astype(np.uint8)
    if map_pts:
        m = np.array(map_pts)
        blend(*px(m[:, 0], m[:, 1]), CYAN, 0.35)
    img = Image.fromarray(arr)
    draw = ImageDraw.Draw(img, 'RGBA')
    pose = pose_of(st)
    now = scan(st['frame'])
    now = now[(now[:, 2] > -SENSOR_HEIGHT_M + 0.12) & (now[:, 2] < 1.3)]
    w = to_world(now, pose)
    a, b = px(w[:, 0], w[:, 1])
    rx, ry = px(pose[0], pose[1])
    for x, y in zip(a[::6], b[::6]):
        draw.line([(rx, ry), (x, y)], fill=(80, 210, 235, 10))
    arr = np.asarray(img).copy()
    for du in (0, -1):
        for dv in (0, -1):
            blend(a + du, b + dv, (170, 245, 255), 1.0)
    img = Image.fromarray(arr)
    draw = ImageDraw.Draw(img, 'RGBA')
    if st['path'] and not done:
        draw.line([px(*p) for p in [pose[:2]] + st['path']], fill=YELLOW + (255,), width=2)
    if st['goal'] and not done:
        a, b = px(*st['goal'])
        draw.ellipse([a - 7, b - 7, a + 7, b + 7], outline=PINK + (255,), width=4)
    hx, hy = px(pose[0] + 0.45 * math.cos(pose[2]), pose[1] + 0.45 * math.sin(pose[2]))
    draw.line([(rx, ry), (hx, hy)], fill=WHITE + (255,), width=3)
    draw.ellipse([rx - 7, ry - 7, rx + 7, ry + 7], fill=RED + (255,), outline=WHITE + (255,),
                 width=2)
    state = ('DONE: nothing left to explore' if done else
             'driving to the next frontier' if st['status'] == 'goal' else
             'starting up' if st['status'] == 'init' else st['status'].replace('_', ' '))
    draw.text((10, 8), 'what the robot has mapped', font=FONT, fill=(240, 240, 240))
    draw.text((10, 30), f"{100 * st['coverage']:.0f} % of the {args.place}  |  "
              f"{len(map_pts)} map points", font=SMALL, fill=(200, 230, 240))
    draw.text((10, PH - 42), state, font=FONT, fill=(255, 200, 90) if not done else GREEN)
    draw.text((10, PH - 20), 'orange: frontier  pink: goal  cyan: LiDAR map', font=SMALL,
              fill=(180, 180, 180))
    return img


def quantize(image: Image.Image) -> Image.Image:
    n = 112 - len(KEY_COLOURS)
    cut = image.quantize(colors=n, method=Image.Quantize.MEDIANCUT)
    palette = cut.getpalette()[:3 * n] + [c for rgb in KEY_COLOURS for c in rgb]
    reference = Image.new('P', (1, 1))
    reference.putpalette(palette)
    return image.quantize(palette=reference, dither=Image.Dither.NONE)


SPLATS = render_splats()
frames = []
for n, st in enumerate(steps + [steps[-1]] * args.hold):
    done = n >= len(steps)
    j = FRAME_INDEX[st['frame']]
    if not done:  # every dumped scan up to this frame goes into the map
        for k in range(max(0, j - args.every + 1), j + 1):
            add_to_map(all_steps[k])
    history = all_steps[max(0, j - args.accumulate + 1):j + 1]
    canvas = Image.new('RGB', (2 * PW, PH), (12, 13, 17))
    canvas.paste(lidar_view(st, history), (0, 0))
    canvas.paste(map_view(st, done), (PW, 0))
    ImageDraw.Draw(canvas).line([(PW, 0), (PW, PH)], fill=(40, 42, 50), width=2)
    frames.append(canvas)
    if n % 20 == 0:
        print('frame', n, flush=True)
if args.mp4:
    import subprocess
    w, h = frames[0].size
    ffmpeg = subprocess.Popen(
        ['ffmpeg', '-y', '-loglevel', 'error', '-f', 'rawvideo', '-pix_fmt', 'rgb24',
         '-s', f'{w}x{h}', '-framerate', f'{1000 / args.ms:.4f}', '-i', '-',
         '-vf', f'scale={2 * w}:{2 * h}:flags=neighbor', '-r', '30', '-c:v', 'libx264',
         '-pix_fmt', 'yuv420p', '-crf', str(args.crf), '-preset', 'slow', '-movflags', '+faststart',
         str(args.mp4)], stdin=subprocess.PIPE)
    for f in frames:
        ffmpeg.stdin.write(f.tobytes())
    ffmpeg.stdin.close()
    ffmpeg.wait()
    print('mp4', args.mp4, args.mp4.stat().st_size)
gif = [quantize(f) for f in frames]
gif[0].save(args.out, save_all=True, append_images=gif[1:], duration=args.ms, loop=0,
            optimize=True)
frames[len(steps) * 3 // 5].save(args.out.with_suffix('.png'))
print('frames', len(frames), args.out.stat().st_size)
