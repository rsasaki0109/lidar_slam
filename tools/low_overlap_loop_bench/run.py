"""Loop closures of several open-source methods on the simulated low-overlap drives.

Every method gets the same odometry, clouds and candidate places, and its loops go into the same
pose graph (graph_based_slam with the walking preset). Only finding, aligning and accepting a loop
differs:

  none           odometry alone
  lidar_slam     this repository's walking preset (small_gicp, mean-distance fitness, drift gate)
  lidar_slam_ndt the same with the NDT registration of the defaults (5 m cells)
  icp_lio_sam    LIO-SAM's rule: point-to-point ICP (30 m correspondences, 100 iterations) of the
                 current keyframe against 25 on each side, accepted below a fitness of 0.3
                 (reimplemented with Open3D on the full clouds; LIO-SAM itself uses its features)
  kiss           KISS-Matcher, then small_gicp VGICP, accepted as KISS-Matcher-SAM does: 50 inliers
                 and 55 % of the source points matched within 1.5 m
  kiss_open      the same without the 55 %, which low overlap cannot reach
  new            low_overlap_loop_closure: true
Added after the held-out runs:
  lidar_slam_open  lidar_slam without the fitness gate; the drift gate stays
  new_prune      new with loop_prune_inconsistent: true
  street         new_outdoor with the pruning and loop_search_from_optimized_poses
  new_outdoor    new with the limits for streets (real.py): explained 0.75, information 0.03

  joint            lidar_slam, then joint_registration: true
  new_joint        new_prune, then joint_registration: true

  python run.py --families crossing backside --seeds 100-119 --out results.jsonl
"""

from __future__ import annotations

import argparse
import json
import multiprocessing
import sys
import tempfile
import time
from pathlib import Path

import numpy as np
import yaml

import sim

ROOT = Path(__file__).resolve().parents[2]
PRESET = ROOT / 'ros/lidarslam/param/lidarslam_mid360_rko_graph_walking.yaml'
METHODS = ('none', 'lidar_slam', 'lidar_slam_ndt', 'icp_lio_sam', 'kiss', 'kiss_open',
           'new', 'lidar_slam_open', 'new_prune', 'new_outdoor', 'joint', 'new_joint',
           'street')
MIN_TRAVEL, RADIUS, CANDIDATES, WINDOW = 30.0, 20.0, 3, 3


def quaternion(r):
    from scipy.spatial.transform import Rotation
    return Rotation.from_matrix(r).as_quat()


def candidates(drive, query, radius=None):
    radius = radius or RADIUS
    position = drive.odometry[:, :3, 3]
    distance = np.linalg.norm(position - position[query], axis=1)
    near = [i for i in range(query)
            if drive.travel[query] - drive.travel[i] >= MIN_TRAVEL and distance[i] < radius]
    return sorted(near, key=lambda i: distance[i])[:CANDIDATES]


def around(drive, index, query, width):
    """Submaps around a candidate; never the ones the query itself is made of."""
    return [k for k in range(max(0, index - width), index + width + 1)
            if k <= query - WINDOW]


def cloud(drive, indices, leaf):
    return sim.voxel_down(sim.merged(drive.scans, drive.odometry, indices), leaf)


def icp_lio_sam(drive, query, max_fitness=0.3):
    import open3d as o3d
    from scipy.spatial import cKDTree
    near = candidates(drive, query, min(RADIUS, 15.0) if RADIUS <= 20.0 else RADIUS)
    if not near:
        return None
    index = near[0]
    history = [k for k in range(max(0, index - 25), index + 26)
               if drive.travel[query] - drive.travel[min(k, query)] >= MIN_TRAVEL]
    a, b = cloud(drive, history, 0.2), cloud(drive, [query], 0.2)
    to_o3d = lambda p: o3d.geometry.PointCloud(o3d.utility.Vector3dVector(p))  # noqa: E731
    result = o3d.pipelines.registration.registration_icp(
        to_o3d(b), to_o3d(a), 30.0, np.eye(4),
        o3d.pipelines.registration.TransformationEstimationPointToPoint(),
        o3d.pipelines.registration.ICPConvergenceCriteria(1e-6, 1e-6, 100))
    t = np.asarray(result.transformation)
    fitness = float(np.mean(cKDTree(a).query(b @ t[:3, :3].T + t[:3, 3])[0] ** 2))
    return (index, t, fitness) if fitness <= max_fitness else None


def _vgicp(target, source, init):
    import small_gicp
    a, tree = small_gicp.preprocess_points(target, downsampling_resolution=0.3)
    b, _ = small_gicp.preprocess_points(source, downsampling_resolution=0.3)
    voxels = small_gicp.GaussianVoxelMap(0.3)
    voxels.insert(a)
    fine = small_gicp.align(voxels, b, init, 1.5) if voxels.size() else None
    # Matched share by distance: VGICP's own inliers only count voxels that are occupied.
    if fine is None or not np.isfinite(fine.T_target_source).all():
        return None, 0.0
    t = fine.T_target_source
    p = b.points()[:, :3] @ t[:3, :3].T + t[:3, 3]
    found = sum(tree.nearest_neighbor_search(np.r_[q, 1.0][:3])[2] < 1.5 ** 2 for q in p[::5])
    return t, found / len(p[::5])


def kiss(drive, query, min_matched=0.55):
    import kiss_matcher
    for index in candidates(drive, query):
        a = cloud(drive, around(drive, index, query, WINDOW), 0.1)
        b = cloud(drive, range(query, query - WINDOW, -1), 0.1)
        matcher = kiss_matcher.KISSMatcher(kiss_matcher.KISSMatcherConfig(0.3))
        solution = matcher.estimate(b.astype(np.float32), a.astype(np.float32))
        if not solution.valid or matcher.get_num_final_inliers() < 50:
            continue
        init = np.eye(4)
        init[:3, :3], init[:3, 3] = solution.rotation, np.ravel(solution.translation)
        t, matched = _vgicp(a, b, init)
        if t is not None and matched > min_matched:
            return index, t, 1.0 - matched
    return None


def external_edges(drive, method):
    step = {'icp_lio_sam': icp_lio_sam, 'kiss': kiss,
            'icp_lio_sam_open': lambda d, q: icp_lio_sam(d, q, np.inf),
            'kiss_open': lambda d, q: kiss(d, q, 0.0)}[method]
    edges = []
    for query in range(len(drive.truth)):
        if not candidates(drive, query):
            continue
        found = step(drive, query)
        if found is not None:
            index, t, fitness = found
            relative = np.linalg.inv(drive.odometry[index]) @ t @ drive.odometry[query]
            _add_edge(edges, (index, query, fitness, relative))
    return edges


def _add_edge(edges, edge, window=8):
    """As graph_based_slam's LoopEdgeSet: of neighbouring loops the one that fits best stays."""
    for k, kept in enumerate(edges):
        if abs(kept[0] - edge[0]) <= window and abs(kept[1] - edge[1]) <= window:
            if edge[2] < kept[2]:
                edges[k] = edge
            return
    edges.append(edge)


def write_edges(path, edges):
    with open(path, 'w') as stream:
        stream.write('from,to,fitness,tx,ty,tz,qx,qy,qz,qw\n')
        for i, q, fitness, t in edges:
            values = [*t[:3, 3], *quaternion(t[:3, :3])]
            stream.write(f'{i},{q},{fitness},' + ','.join(f'{v:.9f}' for v in values) + '\n')


def read_edges(path):
    from scipy.spatial.transform import Rotation
    edges = []
    for line in Path(path).read_text().splitlines()[1:]:
        v = [float(x) for x in line.split(',')]
        t = np.eye(4)
        t[:3, :3], t[:3, 3] = Rotation.from_quat(v[6:10]).as_matrix(), v[3:6]
        edges.append((int(v[0]), int(v[1]), v[2], t))
    return edges


def backend(drive, out, overrides, period=1, preset=None):
    """graph_based_slam on the drive, with a submap every ``period`` s: the optimized poses and the
    loop edges. preset: a parameter file to run as it is, without the settings of the comparison."""
    from lidarslam import _core
    params = yaml.safe_load((preset or PRESET).read_text())['graph_based_slam']['ros__parameters']
    if not preset:
        params |= {'distance_loop_closure': MIN_TRAVEL, 'range_of_searching_loop_closure': RADIUS,
                   'max_loop_candidate_count': CANDIDATES,
                   # Loops as firm as the odometry chain, for every method: with the preset's soft,
                   # robust ones a drift of metres would stay whichever loop is found.
                   'loop_edge_info_constant_trans': 1e4, 'loop_edge_info_constant_rot': 1e6,
                   'loop_edge_robust_kernel_delta': 100.0}
    params |= {'submap_distance_threshold': 1.0,
               'refine': False, 'save_maps': False, 'bag_path': 'simulated', 'output_dir': str(out),
               **overrides}
    log = []
    pipeline = _core.BackendPipeline(params, lambda _, message: log.append(message))
    assert pipeline.configure(), log[-3:]
    pipeline.begin()
    for k, (pose, scan) in enumerate(zip(drive.odometry, drive.scans)):
        header = _core.Header()
        stamp = _core.Stamp()
        stamp.sec, stamp.nanosec = 1000 + period * k, 0
        header.stamp, header.frame_id = stamp, 'odom'
        odometry = _core.Odometry()
        odometry.header, odometry.child_frame_id = header, 'base'
        odometry.position = list(pose[:3, 3])
        odometry.orientation = list(quaternion(pose[:3, :3]))
        packed = _core.PackedCloud()
        header.frame_id = 'base'
        packed.header, packed.height, packed.width = header, 1, len(scan)
        packed.fields = [_core.PointField(n, 4 * i, 7, 1)
                         for i, n in enumerate(('x', 'y', 'z', 'intensity'))]
        packed.point_step, packed.row_step, packed.is_dense = 16, 16 * len(scan), True
        packed.data = np.c_[scan, np.ones(len(scan))].astype(np.float32).tobytes()
        pipeline.add_odometry(odometry)
        pipeline.add_cloud(packed)
    assert pipeline.finish(), log[-3:]
    rows = np.loadtxt(out / 'trajectory_optimized.tum', ndmin=2)
    assert len(rows) == len(drive.truth), (len(rows), len(drive.truth))
    from scipy.spatial.transform import Rotation
    poses = np.tile(np.eye(4), (len(rows), 1, 1))
    poses[:, :3, :3], poses[:, :3, 3] = Rotation.from_quat(rows[:, 4:8]).as_matrix(), rows[:, 1:4]
    # loop_edges.csv also lists the loops that pruning left out of the last optimization.
    final = log[max((k for k, m in enumerate(log) if m.startswith('Offline run complete')),
                    default=0):]
    pruned = {tuple(int(x) for x in m.split('loop edge ')[1].split()[0].split('-'))
              for m in final if m.startswith('[loop_prune] loop edge')}
    return poses, [e for e in read_edges(out / 'loop_edges.csv') if e[:2] not in pruned], log


def ate(poses, truth):
    """RMSE of the positions after the best rigid alignment."""
    a, b = poses[:, :3, 3], truth[:, :3, 3]
    x, y = a - a.mean(0), b - b.mean(0)
    u, _, vt = np.linalg.svd(x.T @ y)
    sign = np.diag([1, 1, np.sign(np.linalg.det(vt.T @ u.T))])
    return float(np.sqrt((((x @ (vt.T @ sign @ u.T).T) - y) ** 2).sum(1).mean()))


def pose_error(relative, truth, i, q):
    e = np.linalg.inv(np.linalg.inv(truth[i]) @ truth[q]) @ relative
    angle = np.degrees(np.arccos(np.clip((np.trace(e[:3, :3]) - 1) / 2, -1, 1)))
    return float(np.linalg.norm(e[:3, 3])), float(angle)


def run_drive(job):
    family, seed, methods, keep = job
    drive = sim.make_drive(family, seed)
    truth, last = drive.truth, len(drive.truth) - 1
    # The end of the drive against its nearest earlier place: how far apart the map is there.
    near = [i for i in range(last) if drive.travel[last] - drive.travel[i] >= MIN_TRAVEL]
    first = min(near, key=lambda i: np.linalg.norm((truth[i] - truth[last])[:3, 3]))
    overlap = sim.true_overlap(drive, around(drive, first, last, WINDOW),
                               range(last, last - WINDOW, -1))
    rows = []
    for method in methods:
        start = time.perf_counter()
        with tempfile.TemporaryDirectory() as tmp:
            tmp = Path(tmp)
            if method == 'none':
                poses, edges = drive.odometry, []
            else:
                overrides = {}
                if method == 'new':
                    overrides = {'low_overlap_loop_closure': True}
                elif method == 'new_prune':
                    overrides = {'low_overlap_loop_closure': True, 'loop_prune_inconsistent': True}
                elif method == 'joint':
                    overrides = {'joint_registration': True}
                elif method == 'new_joint':
                    overrides = {'low_overlap_loop_closure': True, 'loop_prune_inconsistent': True,
                                 'joint_registration': True}
                elif method == 'new_outdoor':
                    overrides = {'low_overlap_loop_closure': True,
                                 'low_overlap_min_explained': 0.75,
                                 'low_overlap_min_information_ratio': 0.03}
                elif method == 'street':
                    overrides = {'low_overlap_loop_closure': True,
                                 'low_overlap_min_explained': 0.75,
                                 'low_overlap_min_information_ratio': 0.03,
                                 'loop_prune_inconsistent': True,
                                 'loop_search_from_optimized_poses': True}
                elif method == 'lidar_slam_open':
                    overrides = {'threshold_loop_closure_score': 1e9}
                elif method == 'lidar_slam_ndt':
                    overrides = {'registration_method': 'NDT', 'ndt_resolution': 5.0}
                elif method != 'lidar_slam':
                    write_edges(tmp / 'fixed.csv', external_edges(drive, method))
                    overrides = {'fixed_loop_edges_path': str(tmp / 'fixed.csv')}
                poses, edges, _ = backend(drive, tmp, overrides)
        errors = [pose_error(t, truth, i, q) for i, q, _, t in edges]
        gap = pose_error(np.linalg.inv(poses[first]) @ poses[last], truth, first, last)
        rows.append({
            'family': family, 'seed': seed, 'method': method, 'submaps': last + 1,
            'overlap': round(overlap, 3), 'ate': round(ate(poses, truth), 4),
            'gap_m': round(gap[0], 4), 'gap_deg': round(gap[1], 3), 'loops': len(edges),
            'wrong': sum(m > 0.5 or d > 5.0 for m, d in errors),
            'loop_errors_m': [round(m, 3) for m, _ in errors],
            'edges': [(i, q) for i, q, _, _ in edges],
            'seconds': round(time.perf_counter() - start, 2)})
        if keep:
            np.savez_compressed(Path(keep) / f'{family}_{seed}_{method}.npz', poses=poses)
    return rows


def main():
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('--families', nargs='+', default=list(sim.FAMILIES))
    parser.add_argument('--seeds', default='100-119', help='first-last')
    parser.add_argument('--methods', nargs='+', default=list(METHODS), choices=METHODS)
    parser.add_argument('--jobs', type=int, default=multiprocessing.cpu_count())
    parser.add_argument('--keep-poses', help='directory for the trajectories')
    parser.add_argument('--out', required=True)
    args = parser.parse_args()
    first, last = (int(x) for x in args.seeds.split('-'))
    if args.keep_poses:
        Path(args.keep_poses).mkdir(parents=True, exist_ok=True)
    work = [(f, s, args.methods, args.keep_poses)
            for f in args.families for s in range(first, last + 1)]
    with multiprocessing.get_context('spawn').Pool(args.jobs, maxtasksperchild=4) as pool, \
            open(args.out, 'w') as stream:
        for rows in pool.imap(run_drive, work):
            for row in rows:
                stream.write(json.dumps(row) + '\n')
            stream.flush()
            print(rows[0]['family'], rows[0]['seed'], ' '.join(
                f"{r['method']}:{r['ate']:.2f}/{r['loops']}/{r['wrong']}" for r in rows),
                file=sys.stderr, flush=True)


if __name__ == '__main__':
    main()
