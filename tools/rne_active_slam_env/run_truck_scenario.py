#!/usr/bin/env python3
r"""Failure scenario in simulation: a truck drives beside the robot.

The robot drives straight down a street at 1 m/s with a Livox Mid-360 (rne_active_slam_env,
RobotNativeEngine's sensor model). A truck (12 m x 2.5 m x 3.4 m, a moving box) comes up from
behind, drives beside the robot at its speed, then pulls away. The truck fills much of the scan
and does not move relative to the sensor while it is beside it, so scan matching is pulled
towards "the robot is not moving". The run feeds every frame to ``lidarslam.live.Session``
(RKO-LIO and graph_based_slam) and compares the odometry with the ground truth.

Scenarios:

- ``none``: the street without the truck (the control).
- ``alongside``: the truck comes up from behind, stays beside the robot for 30 s at its speed,
  then pulls away.
- ``parked``: the same truck parked beside the street; the robot drives past it.
- ``overtake``: the truck passes the robot at 2 m/s without staying beside it.

Writes frames.csv (truth and odometry per frame, the truck's share of the scan), metrics.json
and errors.png to the output directory.

  cargo build --release --manifest-path tools/rne_active_slam_env/Cargo.toml
  python3 tools/rne_active_slam_env/run_truck_scenario.py --scenario alongside --out /tmp/truck
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path
import sys
from typing import Any

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from run_closed_loop import cloud_message, Env, imu_message, ROOT, yaw_of  # noqa: E402, I101

FRAME_S = 0.1
SETTLE_S = 3.0  # stand still while RKO-LIO initializes
SPEED = 1.0
DURATION_S = 90.0
STREET_LENGTH = 160.0
TRUCK_LENGTH = 12.0
TRUCK_WIDTH = 2.5
TRUCK_Z = (0.4, 3.8)
SCENARIOS = ('none', 'alongside', 'parked', 'overtake')


def robot_x(t: float) -> float:
    """Return the robot's x at time t: still, then 1 m/s^2 up to SPEED (the env's limits)."""
    if t <= SETTLE_S:
        return 0.0
    ramp = SPEED  # seconds to reach SPEED at 1 m/s^2
    if t <= SETTLE_S + ramp:
        return 0.5 * (t - SETTLE_S) ** 2
    return 0.5 * ramp * SPEED + SPEED * (t - SETTLE_S - ramp)


def truck_keyframes(scenario: str) -> list[list[float]]:
    """Return the truck's keyframes, [t, x of its centre], for the scenario."""
    if scenario == 'alongside':
        # From 20 m behind, level with the robot at 20 s, beside it until 50 s, then away at
        # 3 m/s.
        return [[0.0, -20.0], [20.0, robot_x(20.0)], [50.0, robot_x(50.0)],
                [70.0, robot_x(50.0) + 60.0]]
    if scenario == 'overtake':
        # 2 m/s from 30 m behind: level with the robot at about 34 s.
        return [[0.0, -30.0], [DURATION_S, -30.0 + 2.0 * DURATION_S]]
    if scenario == 'parked':
        return [[0.0, 40.0]]
    return []


def street_world(scenario: str, gap: float, seed: int, imu_noise_scale: float
                 ) -> dict[str, Any]:
    """Build a street along +x: facades 7 m left and 9 m right, door frames every 4 m, posts."""
    boxes: list[dict[str, Any]] = [
        {'min': [-40.0, -12.0, -0.1], 'max': [STREET_LENGTH + 40.0, 12.0, 0.0]}]
    for y0, y1 in ((7.0, 7.3), (-9.3, -9.0)):
        boxes.append({'min': [-40.0, y0, 0.0], 'max': [STREET_LENGTH + 40.0, y1, 6.0]})
        inner = y0 if y0 > 0 else y1
        depth = -0.2 if y0 > 0 else 0.2
        for k in range(int((STREET_LENGTH + 80.0) / 4.0)):
            x = -40.0 + 4.0 * k
            ys = sorted((inner, inner + depth))
            boxes.append({'min': [x, ys[0], 0.0], 'max': [x + 0.3, ys[1], 3.0]})
    for k in range(int((STREET_LENGTH + 80.0) / 15.0)):
        x = -40.0 + 15.0 * k
        boxes.append({'min': [x, 5.0, 0.0], 'max': [x + 0.15, 5.15, 4.0]})
    world: dict[str, Any] = {'boxes': boxes, 'start': [0.0, 0.0, 0.0], 'seed': seed,
                             'imu_noise_scale': imu_noise_scale}
    keys = truck_keyframes(scenario)
    if keys:
        near, far = -gap, -gap - TRUCK_WIDTH  # the truck drives on the robot's right
        world['movers'] = [{
            'min': [-0.5 * TRUCK_LENGTH, far, TRUCK_Z[0]],
            'max': [0.5 * TRUCK_LENGTH, near, TRUCK_Z[1]],
            'keyframes': [[t, x, 0.0] for t, x in keys]}]
    return world


def truck_x(world: dict[str, Any], t: float) -> float | None:
    """Return the truck's centre x at time t (as the env interpolates its keyframes)."""
    movers = world.get('movers')
    if not movers:
        return None
    keys = movers[0]['keyframes']
    times = [k[0] for k in keys]
    return float(np.interp(t, times, [k[1] for k in keys]))


def save_plot(rows: list[dict[str, float]], phases: list[tuple[float, float, str]],
              path: Path, title: str) -> None:
    """Plot the odometry error and the truck's share of the scan over time."""
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt

    t = np.array([r['t'] for r in rows])
    fig, (ax0, ax1) = plt.subplots(2, 1, figsize=(9, 5.5), sharex=True)
    ax0.plot(t, [r['along_error'] for r in rows], label='along the street', color='#1f77b4')
    ax0.plot(t, [r['lateral_error'] for r in rows], label='across', color='#ff7f0e')
    ax0.set_ylabel('odometry error [m]')
    ax0.legend(loc='upper left')
    ax0.grid(alpha=0.3)
    ax1.plot(t, [r['truck_share'] for r in rows], color='#555555')
    ax1.set_ylabel("truck's share of the scan")
    ax1.set_xlabel('time [s]')
    ax1.set_ylim(0, 1)
    ax1.grid(alpha=0.3)
    for a, b, label in phases:
        for ax in (ax0, ax1):
            ax.axvspan(a, b, color='#d62728', alpha=0.08)
        ax0.text(0.5 * (a + b), ax0.get_ylim()[1], label, ha='center', va='top', fontsize=8)
    fig.suptitle(title)
    fig.tight_layout()
    fig.savefig(path, dpi=110)
    plt.close(fig)


def main(argv: list[str] | None = None) -> int:
    """Run one scenario and write its frames, metrics and plot."""
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('--scenario', default='alongside', choices=SCENARIOS)
    parser.add_argument('--gap', type=float, default=1.5,
                        help="lateral gap between the robot's path and the truck's side [m]")
    parser.add_argument('--seed', type=int, default=1)
    parser.add_argument('--imu-noise-scale', type=float, default=1.0)
    parser.add_argument('--sector-check', action='store_true',
                        help="turn on RKO-LIO's point_to_plane_diagnostics and keep its sector "
                        'consistency per scan (sector.csv; it also feeds the point-to-plane '
                        'Hessian to the pose covariance)')
    parser.add_argument('--sector-reject', type=float, default=0.0, metavar='M',
                        help="RKO-LIO's sector_reject_disagreement: leave a sector that disagrees "
                        'by at least M metres out of registration and the map update (0: off)')
    parser.add_argument('--out', type=Path, required=True)
    parser.add_argument('--rko-param', type=Path,
                        default=ROOT / 'ros' / 'lidarslam' / 'param' /
                        'rko_lio_mid360_walking.yaml')
    parser.add_argument('--lidarslam-param', type=Path,
                        default=ROOT / 'ros' / 'lidarslam' / 'param' /
                        'lidarslam_mid360_rko_graph_walking.yaml')
    args = parser.parse_args(argv)

    from lidarslam import _core, backend
    from lidarslam.live import Session
    sys.path.insert(0, str(ROOT / 'scripts'))
    from run_rko_lio_graph_core import odometry_parameters

    out = args.out.resolve()
    out.mkdir(parents=True, exist_ok=True)
    world = street_world(args.scenario, args.gap, args.seed, args.imu_noise_scale)
    world_file = out / 'world.json'
    world_file.write_text(json.dumps(world) + '\n', encoding='utf-8')

    odometry = odometry_parameters(args.rko_param.resolve(), '/livox/lidar', '/livox/imu',
                                   'livox_frame', None, None)
    odometry['imu_acceleration_unit'] = 'auto'  # the env sends g, as the Mid-360 driver does
    if args.sector_check:
        odometry['point_to_plane_diagnostics'] = True
    if args.sector_reject > 0.0:
        odometry['sector_reject_disagreement'] = args.sector_reject
    graph = backend.load_parameters(args.lidarslam_param.resolve())
    backend_log = open(out / 'backend.log', 'w', encoding='utf-8')
    session = Session(odometry, graph, out / 'slam',
                      log=lambda level, msg: backend_log.write(f'[{level}] {msg}\n'))
    # Keep each scan's odometry output (pose, deskewed scan) for offline analysis, in the
    # format of tools/readme_media/degeneracy_demo/render_degeneracy_real_demo.py.
    scans: list[tuple[int, Any, np.ndarray]] = []
    # (time_ns, sector disagreement [m], sectors left out: bit s for sector s)
    sectors: list[tuple[int, float, int]] = []

    class KeepingDriver:
        """Forward to the session's odometry driver, keeping a copy of each output."""

        def __init__(self, driver: Any):
            self._inner = driver

        def __getattr__(self, name: str) -> Any:
            return getattr(self._inner, name)

        def take_outputs(self) -> list[dict[str, Any]]:
            outputs = self._inner.take_outputs()
            for output in outputs:
                scans.append((output['time_ns'], np.asarray(output['pose'], float),
                              np.asarray(output['deskewed_scan'], np.float32).reshape(-1, 3)))
                sectors.append((output['time_ns'],
                                float(output.get('sector_disagreement', float('nan'))),
                                int(output.get('rejected_sectors', 0))))
            return outputs

    session._driver = KeepingDriver(session._driver)
    env = Env(world_file)
    truth: list[tuple[float, float, float, float]] = []  # (t at the frame end, x, y, yaw)
    shares: list[tuple[float, float, int]] = []  # (t at the frame end, truck share, points)
    t0_ns = None
    imu_log: list[np.ndarray] = []
    try:
        for frame in range(int(DURATION_S / FRAME_S)):
            t_end = (frame + 1) * FRAME_S
            v = SPEED if t_end > SETTLE_S else 0.0
            header, points, imu = env.step(v, 0.0)
            imu_log.append(np.array(imu))
            for sample in imu:
                session.add_imu(imu_message(_core, sample))
            stamp = int(points['timestamp'].min()) if len(points) else header['stamp_ns']
            session.add_lidar(cloud_message(_core, stamp, points))
            tx, ty, tyaw = header['truth']
            if t0_ns is None:
                t0_ns = header['stamp_ns']
            truth.append((t_end, tx, ty, tyaw))
            # The truck's share: points on its near side (right of the robot, at its height,
            # within its length at the frame's middle).
            share = 0.0
            cx = truck_x(world, t_end - 0.5 * FRAME_S)
            if cx is not None and len(points):
                px = points['x'] + tx  # the robot faces +x and stays on y = 0
                on_truck = ((np.abs(px - cx) < 0.5 * TRUCK_LENGTH + 0.3)
                            & (points['y'] < -args.gap + 0.3)
                            & (points['y'] > -args.gap - TRUCK_WIDTH - 0.3)
                            & (points['z'] > TRUCK_Z[0] - 0.5 - 0.1))
                share = float(on_truck.mean())
            shares.append((t_end, share, int(len(points))))
    finally:
        env.close()
    summary = session.finish()
    backend_log.close()

    imu_all = np.concatenate(imu_log)
    np.savez_compressed(out / 'imu.npz', t=(imu_all['stamp'] - t0_ns) * 1e-9,
                        gyro=imu_all['gyro'], accel_g=imu_all['accel'])

    if scans:
        np.savez_compressed(
            out / 'odometry.npz', time_ns=np.array([s[0] for s in scans], np.int64),
            pose=np.array([s[1] for s in scans]),
            scan_sizes=np.array([len(s[2]) for s in scans]),
            scan_points=np.concatenate([s[2] for s in scans]),
            lidar2base=np.array(odometry.get('extrinsic_lidar2base_quat_xyzw_xyz',
                                             [0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0]), float))

    if args.sector_check and sectors:
        with open(out / 'sector.csv', 'w', newline='', encoding='utf-8') as f:
            f.write('time,disagreement_m,rejected_sectors\n')
            for time_ns, value, rejected in sectors:
                f.write(f'{(time_ns - t0_ns) * 1e-9:.6f},{value:.6f},{rejected}\n')

    # Each live pose against the truth at its own stamp. (The newest pose after a frame can
    # still be the previous scan's: RKO-LIO outputs a scan once IMU data past its end is in.)
    truth_arr = np.array(truth)
    share_arr = np.array(shares)
    rows: list[dict[str, float]] = []
    for pose in session.poses:
        t = pose['stamp_sec'] - t0_ns * 1e-9
        if t < truth_arr[0, 0] or t > truth_arr[-1, 0]:
            continue
        tx, ty, tyaw = (float(np.interp(t, truth_arr[:, 0], truth_arr[:, k])) for k in (1, 2, 3))
        o = pose['odometry']
        cx = truck_x(world, t)
        rows.append({'t': t, 'truth_x': tx, 'truth_y': ty, 'truth_yaw': tyaw,
                     'est_x': o[0], 'est_y': o[1], 'est_yaw': yaw_of(o[3:7]),
                     'along_error': o[0] - tx, 'lateral_error': o[1] - ty,
                     'truck_x': cx if cx is not None else float('nan'),
                     'truck_share': float(np.interp(t, share_arr[:, 0], share_arr[:, 1]))})

    with open(out / 'frames.csv', 'w', encoding='utf-8') as f:
        f.write(','.join(rows[0]) + '\n')
        for r in rows:
            f.write(','.join(f'{v:.6f}' if isinstance(v, float) else str(v)
                             for v in r.values()) + '\n')

    beside = [r for r in rows if r['truck_share'] > 0.2]
    phases: list[tuple[float, float, str]] = []
    if beside:
        phases.append((beside[0]['t'], beside[-1]['t'], 'truck beside (share > 20 %)'))
    last = rows[-1]
    metrics = {
        'scenario': args.scenario, 'gap_m': args.gap, 'seed': args.seed,
        'distance_m': last['truth_x'],
        'final_along_error_m': last['along_error'],
        'final_lateral_error_m': last['lateral_error'],
        'max_abs_along_error_m': max(abs(r['along_error']) for r in rows),
        'max_abs_lateral_error_m': max(abs(r['lateral_error']) for r in rows),
        'max_truck_share': max(r['truck_share'] for r in rows),
        'frames_truck_share_over_20pct': len(beside),
        'backend_summary': {k: v for k, v in summary.items()
                            if isinstance(v, (int, float, str, bool))},
    }
    if beside:
        a, b = beside[0], beside[-1]
        metrics['along_error_change_while_beside_m'] = b['along_error'] - a['along_error']
        metrics['beside_s'] = [a['t'], b['t']]
    (out / 'metrics.json').write_text(json.dumps(metrics, indent=2) + '\n', encoding='utf-8')
    save_plot(rows, phases, out / 'errors.png',
              f'{args.scenario}: odometry against the truth (gap {args.gap} m)')
    print(json.dumps(metrics, indent=2))
    return 0


if __name__ == '__main__':
    sys.exit(main())
