"""lidarslam backend without ROS 2 on a synthetic backend input (CI smoke test).

Odometry and clouds of a sensor walking twice around a 12 m x 8 m box room, as the frontend
records them for the backend (equal stamps, clouds in the odometry child frame). The backend must
run end to end, write the runner's files and give the same bytes twice. Byte identity with the
ROS 2 runner is checked on real logs (docs/roadmap/ros-free-core-2026-11.md), not here.
"""

from __future__ import annotations

import hashlib
import math
from pathlib import Path

import pytest

lidarslam = pytest.importorskip('lidarslam')
import numpy as np  # noqa: E402
core = pytest.importorskip('lidarslam._core')
if not hasattr(core, 'BackendPipeline'):
    pytest.skip('lidarslam built without the backend', allow_module_level=True)

from lidarslam.backend import load_parameters, run  # noqa: E402
from lidarslam.params import apply_overrides, unread_overrides  # noqa: E402
from rosbags.rosbag2 import StoragePlugin, Writer  # noqa: E402
from rosbags.typesys import Stores, get_typestore  # noqa: E402

TS = get_typestore(Stores.ROS2_JAZZY)
M = TS.types


def _room(rng: np.random.Generator, n: int = 8000) -> np.ndarray:
    half = np.array([6.0, 4.0, 1.5])
    pts = rng.uniform(-half, half, size=(n, 3))
    axis = rng.integers(0, 3, size=n)
    pts[np.arange(n), axis] = rng.choice([-1.0, 1.0], size=n) * half[axis]
    pillars = np.repeat(np.array([[-3.0, -1.5], [2.0, 1.0], [4.0, -2.5]]), 300, axis=0)
    pillars = np.column_stack([pillars + rng.normal(0, 0.1, size=pillars.shape),
                               rng.uniform(-1.5, 1.5, size=len(pillars))])
    return np.vstack([pts, pillars])


def _path(k: int, n: int, laps: int = 2) -> tuple[np.ndarray, float]:
    """Laps of an ellipse inside the room; position and yaw."""
    t = 2.0 * laps * math.pi * k / n
    pos = np.array([4.0 * math.cos(t), 2.5 * math.sin(t), 0.0])
    yaw = math.atan2(2.5 * math.cos(t), -4.0 * math.sin(t))
    return pos, yaw


def _write_input(path: Path, frames: int = 160, laps: int = 2, drift=lambda lap: 0.0) -> None:
    """Write the input; drift(laps walked) is the odometry's height error [m]."""
    rng = np.random.default_rng(3)
    room = _room(rng)
    header, time = M['std_msgs/msg/Header'], M['builtin_interfaces/msg/Time']
    pf = M['sensor_msgs/msg/PointField']
    fields = [pf(name=n, offset=4 * i, datatype=7, count=1)
              for i, n in enumerate(('x', 'y', 'z', 'intensity'))]
    point, quat = M['geometry_msgs/msg/Point'], M['geometry_msgs/msg/Quaternion']
    pose_cov = M['geometry_msgs/msg/PoseWithCovariance']
    twist_cov = M['geometry_msgs/msg/TwistWithCovariance']
    twist, vec = M['geometry_msgs/msg/Twist'], M['geometry_msgs/msg/Vector3']
    start = 1_700_000_000 * 10**9
    with Writer(path, version=8, storage_plugin=StoragePlugin.MCAP) as writer:
        odom_conn = writer.add_connection('/rko_lio/odometry', 'nav_msgs/msg/Odometry', typestore=TS)
        cloud_conn = writer.add_connection('/rko_lio/frame', 'sensor_msgs/msg/PointCloud2',
                                           typestore=TS)
        for k in range(frames):
            stamp = start + k * 100_000_000
            sec, nsec = divmod(stamp, 10**9)
            pos, yaw = _path(k, frames, laps)
            error = drift(laps * k / frames)
            c, s = math.cos(yaw), math.sin(yaw)
            rot = np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])
            local = (room - pos) @ rot  # world -> sensor (R^T (p - t))
            local = local[np.linalg.norm(local[:, :2], axis=1) < 15.0]
            local = local + rng.normal(0.0, 0.01, size=local.shape)
            rec = np.zeros(len(local), dtype=[('x', '<f4'), ('y', '<f4'), ('z', '<f4'),
                                              ('intensity', '<f4')])
            rec['x'], rec['y'], rec['z'] = local[:, 0], local[:, 1], local[:, 2]
            rec['intensity'] = 10.0
            cloud = M['sensor_msgs/msg/PointCloud2'](
                header=header(stamp=time(sec=sec, nanosec=nsec), frame_id='base_link'), height=1, width=len(rec), fields=fields, is_bigendian=False,
                point_step=16, row_step=16 * len(rec), data=rec.view(np.uint8).copy(),
                is_dense=True)
            odom = M['nav_msgs/msg/Odometry'](
                header=header(stamp=time(sec=sec, nanosec=nsec), frame_id='odom'),
                child_frame_id='base_link',
                pose=pose_cov(pose=M['geometry_msgs/msg/Pose'](
                    position=point(x=pos[0], y=pos[1], z=pos[2] + error),
                    orientation=quat(x=0.0, y=0.0, z=math.sin(yaw / 2), w=math.cos(yaw / 2))),
                    covariance=np.eye(6).ravel() * 1e-4),
                twist=twist_cov(twist=twist(linear=vec(x=0.0, y=0.0, z=0.0),
                                            angular=vec(x=0.0, y=0.0, z=0.0)),
                                covariance=np.zeros(36)))
            writer.write(odom_conn, stamp, TS.serialize_cdr(odom, 'nav_msgs/msg/Odometry'))
            writer.write(cloud_conn, stamp,
                         TS.serialize_cdr(cloud, 'sensor_msgs/msg/PointCloud2'))


def _digests(directory: Path) -> dict[str, str]:
    return {p.name: hashlib.md5(p.read_bytes()).hexdigest()
            for p in sorted(directory.iterdir()) if p.is_file()}


def test_walk_around_a_room(tmp_path: Path) -> None:
    log = tmp_path / 'backend_input'
    _write_input(log)
    params_file = tmp_path / 'params.yaml'
    params_file.write_text(
        'graph_based_slam:\n'
        '  ros__parameters:\n'
        '    registration_method: "SMALL_GICP"\n'
        '    gicp_max_correspondence_distance: 0.5\n'
        '    ndt_num_threads: 1\n'  # one registration thread: deterministic, as the presets
        '    voxel_leaf_size: 0.2\n'
        '    submap_distance_threshold: 1.5\n'
        '    refine: true\n'
        'scan_matcher:\n'
        '  ros__parameters:\n'
        '    registration_method: "NDT"\n',
        encoding='utf-8')
    params = apply_overrides(load_parameters(params_file), [
        'causal_trajectory_output:=true',
        # Neither is read: the backend warns about each, and the output is the same as without.
        'graph_based_slam:refine:=false', 'submap_distance_treshold:=3.0'])
    assert params['registration_method'] == 'SMALL_GICP'  # only the graph_based_slam section

    messages: list[tuple[str, str]] = []
    summary = run(log, params, tmp_path / 'out1', log=lambda level, msg: messages.append(
        (level, msg)))
    assert summary == {'output_dir': str(tmp_path / 'out1'), 'odometry_messages': 160,
                       'cloud_messages': 160, 'gnss_fixes': 0,
                       'imu_messages': 0, 'barometer_messages': 0}
    assert any('Offline run complete: 160 pairs' in msg for _, msg in messages)
    assert not [msg for level, msg in messages if level == 'ERROR']
    assert [msg for level, msg in messages if level == 'WARN' and '(set with -p)' in msg] == [
        "parameter 'graph_based_slam:refine' (set with -p) is not read and has no effect; "
        "-p takes the bare name: 'refine:=...'",
        "parameter 'submap_distance_treshold' (set with -p) is not read and has no effect; "
        "did you mean 'submap_distance_threshold'?"]

    out = tmp_path / 'out1'
    for name in ('trajectory_raw.tum', 'trajectory_optimized.tum', 'loop_edges.csv',
                 'registration_plugin_receipt.yaml', 'trajectory_causal.tum'):
        assert (out / name).is_file(), name
    submaps = np.loadtxt(out / 'trajectory_raw.tum', ndmin=2)
    assert len(submaps) >= 20  # ~50 m walked, a submap every 1.5 m
    assert 'resolved_class: "lidarslam_builtin/BackendSmallGicp"' in (
        out / 'registration_plugin_receipt.yaml').read_text()

    run(log, params, tmp_path / 'out2', log=lambda level, msg: None)
    # trajectory_causal.tum models the loop worker's delay with the measured compute time, so it
    # varies between runs by design; every other file is deterministic.
    first, second = _digests(tmp_path / 'out1'), _digests(tmp_path / 'out2')
    del first['trajectory_causal.tum'], second['trajectory_causal.tum']
    assert first == second


def test_loop_search_from_optimized_poses(tmp_path: Path) -> None:
    """
    Keep finding loops after the odometry has left the search range.

    The odometry drifts 0.4 m over the second lap and 1.6 m over the third. The loops up to there
    tie the laps together, but only loop_search_from_optimized_poses looks where they put the robot.
    With the gravity prior, as in the car preset that turns the search on. The live pose follows the
    same loops.

    The third lap drifts 0.09 m per submap. With the default loop_edge_dedup_index_window of 8 an
    accepted loop holds off the next ones until the drift is close to the search range of 0.8 m, and
    whether the loops go on is up to the noise. The submaps after the last loop keep their drift,
    so the end error is about 0.13 m plus 0.09 m for each of them.
    """
    log = tmp_path / 'backend_input'
    _write_input(log, frames=240, laps=3, drift=lambda lap: float(
        np.interp(lap, [1.0, 2.0, 3.0], [0.0, 0.4, 2.0])))
    params_file = tmp_path / 'params.yaml'
    params_file.write_text(
        'graph_based_slam:\n'
        '  ros__parameters:\n'
        '    registration_method: "SMALL_GICP"\n'
        '    gicp_max_correspondence_distance: 1.0\n'
        '    ndt_num_threads: 1\n'
        '    voxel_leaf_size: 0.2\n'
        '    submap_distance_threshold: 1.0\n'
        '    distance_loop_closure: 15.0\n'
        '    loop_edge_dedup_index_window: 2\n'
        '    gravity_prior_info: 1000.0\n'
        '    causal_trajectory_output: true\n'
        '    range_of_searching_loop_closure: 0.8\n',
        encoding='utf-8')
    last_query, end_error, live_error = {}, {}, {}
    for on in (False, True):
        out = tmp_path / str(on)
        params = apply_overrides(
            load_parameters(params_file), [f'loop_search_from_optimized_poses:={str(on).lower()}'])
        run(log, params, out, log=lambda level, msg: None)
        edges = np.loadtxt(out / 'loop_edges.csv', delimiter=',', skiprows=1, ndmin=2)
        poses = np.loadtxt(out / 'trajectory_optimized.tum', ndmin=2)
        last_query[on] = len(poses) - 1 - int(edges[:, 1].max())
        truth, _ = _path(round((poses[-1, 0] - 1_700_000_000) * 10), 240, 3)
        end_error[on] = float(np.linalg.norm(poses[-1, 1:4] - truth))
        live = np.loadtxt(out / 'trajectory_causal.tum', ndmin=2)
        truth, _ = _path(round((live[-1, 0] - 1_700_000_000) * 10), 240, 3)
        live_error[on] = float(np.linalg.norm(live[-1, 1:4] - truth))
    assert last_query[True] <= 3 < last_query[False]
    assert end_error[True] < 0.5 < 1.0 < end_error[False]
    assert live_error[True] < 0.5 < 1.0 < live_error[False]


def test_pose_graph_iterations(tmp_path: Path) -> None:
    """A hundred steps are the default; the second lap's drift of 0.4 m takes more than one."""
    log = tmp_path / 'backend_input'
    _write_input(log, drift=lambda lap: 0.4 * max(0.0, lap - 1.0))
    params_file = tmp_path / 'params.yaml'
    params_file.write_text(
        'graph_based_slam:\n'
        '  ros__parameters:\n'
        '    registration_method: "SMALL_GICP"\n'
        '    gicp_max_correspondence_distance: 1.0\n'
        '    ndt_num_threads: 1\n'
        '    voxel_leaf_size: 0.2\n'
        '    submap_distance_threshold: 1.5\n',
        encoding='utf-8')
    digests = {}
    for name, overrides in (('default', []), ('hundred', ['pose_graph_iterations:=100']),
                            ('one', ['pose_graph_iterations:=1'])):
        run(log, apply_overrides(load_parameters(params_file), overrides), tmp_path / name,
            log=lambda level, msg: None)
        digests[name] = _digests(tmp_path / name)
    assert digests['default'] == digests['hundred']
    assert digests['one']['trajectory_optimized.tum'] != digests['hundred']['trajectory_optimized.tum']
    assert digests['one']['loop_edges.csv'] == digests['hundred']['loop_edges.csv']


def test_joint_registration(tmp_path: Path) -> None:
    """The second lap's drift of 0.4 m goes without any loop edge, the same for any threads."""
    log = tmp_path / 'backend_input'
    _write_input(log, drift=lambda lap: 0.4 * max(0.0, lap - 1.0))
    params_file = tmp_path / 'params.yaml'
    params_file.write_text(
        'graph_based_slam:\n'
        '  ros__parameters:\n'
        '    registration_method: "SMALL_GICP"\n'
        '    ndt_num_threads: 1\n'
        '    submap_distance_threshold: 1.5\n'
        '    range_of_searching_loop_closure: 0.0\n',  # no loop search
        encoding='utf-8')
    end_error, digests = {}, {}
    for name, overrides in (
            ('off', []), ('on', ['joint_registration:=true']),
            ('one', ['joint_registration:=true', 'joint_registration_num_threads:=1'])):
        out = tmp_path / name
        run(log, apply_overrides(load_parameters(params_file), overrides), out,
            log=lambda level, msg: None)
        poses = np.loadtxt(out / 'trajectory_optimized.tum', ndmin=2)
        end_error[name] = abs(poses[-1, 3])
        digests[name] = _digests(out)
        assert len((out / 'loop_edges.csv').read_text().splitlines()) == 1
    assert end_error['off'] > 0.3
    assert end_error['on'] < 0.05
    assert digests['on'] == digests['one']
    assert not (tmp_path / 'off' / 'joint_registration_report.yaml').exists()
    assert 'status: refined' in (tmp_path / 'on' / 'joint_registration_report.yaml').read_text()


def test_added_loop_edges(tmp_path: Path) -> None:
    """A loop given by hand closes the drift, can be given again, and is refused when wrong."""
    log = tmp_path / 'backend_input'
    _write_input(log, drift=lambda lap: 0.8 * max(0.0, lap - 1.0))
    params_file = tmp_path / 'params.yaml'
    params_file.write_text(
        'graph_based_slam:\n'
        '  ros__parameters:\n'
        '    registration_method: "SMALL_GICP"\n'
        '    ndt_num_threads: 1\n'
        '    submap_distance_threshold: 1.5\n'
        '    range_of_searching_loop_closure: 0.0\n',  # no loop search
        encoding='utf-8')

    def solve(name, edges=None):
        out = tmp_path / name
        overrides = [] if edges is None else [f'added_loop_edges_path:={edges}']
        messages = []
        try:
            run(log, apply_overrides(load_parameters(params_file), overrides), out,
                log=lambda level, msg: messages.append(msg))
        except Exception as error:  # the messages say why
            messages.append(repr(error))
            return None, messages
        return np.loadtxt(out / 'trajectory_optimized.tum', ndmin=2), messages

    before, _ = solve('off')
    last = len(before) - 1
    first = int(np.argmin(np.linalg.norm(before[:last // 2, 1:4] - before[last, 1:4], axis=1)))
    assert before[last, 3] - before[first, 3] > 0.6
    header = 'from,to,search_radius_m,tx,ty,tz,qx,qy,qz,qw\n'
    guess = tmp_path / 'guess.csv'
    # Said to be the same place and heading: a metre or so and a few degrees off.
    guess.write_text(header + f'{first},{last},2,0,0,0,0,0,0,1\n', encoding='utf-8')
    after, messages = solve('on', guess)
    assert after is not None, messages[-3:]
    assert abs(after[last, 3] - after[first, 3]) < 0.1
    assert any(f'Added loop {first}-{last}: registered' in m for m in messages)
    assert len((tmp_path / 'on/loop_edges.csv').read_text().splitlines()) == 2
    again, _ = solve('again', tmp_path / 'on/added_loop_edges.csv')
    np.testing.assert_allclose(again, after, atol=1e-6)

    guess.write_text(header + f'{first},{last},1,0,0,0,0,0,0.38,0.92\n', encoding='utf-8')
    refused, messages = solve('wrong', guess)
    assert refused is None
    assert any('refused (' in m for m in messages), messages[-3:]


def test_pose_uncertainty_outputs(tmp_path: Path) -> None:
    """
    Check pose_uncertainty_output and pose_uncertainty_timeline.

    They are report-only and deterministic, and a loop closure lowers the newest submap's
    uncertainty (docs/roadmap/active-slam-2026-11.md, P1).
    """
    log = tmp_path / 'backend_input'
    _write_input(log)
    params_file = tmp_path / 'params.yaml'
    params_file.write_text(
        'graph_based_slam:\n'
        '  ros__parameters:\n'
        '    registration_method: "SMALL_GICP"\n'
        '    gicp_max_correspondence_distance: 0.5\n'
        '    ndt_num_threads: 1\n'
        '    voxel_leaf_size: 0.2\n'
        '    submap_distance_threshold: 1.5\n',
        encoding='utf-8')
    base = load_parameters(params_file)
    on = apply_overrides(  # apply_overrides changes the dict it is given
        dict(base), ['pose_uncertainty_output:=true', 'pose_uncertainty_timeline:=true',
                     'active_exploration_timeline:=true'])
    run(log, base, tmp_path / 'off', log=lambda level, msg: None)
    run(log, on, tmp_path / 'on1', log=lambda level, msg: None)
    run(log, on, tmp_path / 'on2', log=lambda level, msg: None)

    off, on1, on2 = (_digests(tmp_path / d) for d in ('off', 'on1', 'on2'))
    assert on1 == on2
    added = {'pose_uncertainty.csv', 'pose_uncertainty_summary.yaml',
             'pose_uncertainty_timeline.csv', 'pose_uncertainty_timeline_loops.csv',
             'active_exploration_timeline.csv'}
    assert set(on1) - set(off) == added
    assert {name: on1[name] for name in off} == off  # every other output unchanged

    summary = (tmp_path / 'on1' / 'pose_uncertainty_summary.yaml').read_text()
    assert summary.startswith('ok: true\n')
    final = np.genfromtxt(tmp_path / 'on1' / 'pose_uncertainty.csv', delimiter=',', names=True)
    assert final['fixed'][0] == 1 and not final['fixed'][1:].any()
    assert (final['sigma_translation_max'][1:] > 0).all()

    timeline = np.genfromtxt(tmp_path / 'on1' / 'pose_uncertainty_timeline.csv', delimiter=',',
                             names=True)
    newest = {}  # step -> (loop edges, sigma of the newest submap)
    for row in timeline:
        newest[int(row['step'])] = (int(row['loop_edges']), float(row['sigma_translation_max']))
    steps = sorted(newest)
    closing = [s for s in steps[1:] if newest[s][0] > newest[s - 1][0]]
    assert closing, 'the second lap closes a loop'
    first = closing[0]
    assert newest[first][1] < 0.5 * newest[first - 1][1]

    # The room is in view from the start: no frontier is left, so the explorer is done; it
    # never revisits (no trigger set).
    decisions = (tmp_path / 'on1' / 'active_exploration_timeline.csv').read_text().splitlines()
    assert len(decisions) == 1 + len(steps)
    assert all(',exploration_done,' in row for row in decisions[1:])


def test_unread_overrides() -> None:
    requested = ['threshold_loop_closure_score', 'refine', 'registration_method']
    assert unread_overrides(['refine', 'registration_method'], requested) == []
    assert unread_overrides(['graph_based_slam:threshold_loop_closure_score'], requested) == [
        "parameter 'graph_based_slam:threshold_loop_closure_score' (set with -p) is not read "
        "and has no effect; -p takes the bare name: 'threshold_loop_closure_score:=...'"]
    assert unread_overrides(['no_such_parameter_at_all'], requested) == [
        "parameter 'no_such_parameter_at_all' (set with -p) is not read and has no effect"]
    params = {'refine': True}
    overridden = apply_overrides(params, ['refine:=false', 'x:=1', 'refine:=true'])
    assert params == overridden == {'refine': True, 'x': 1}  # the given dict is changed too
    assert overridden.overrides == ('refine', 'x')


def test_parameter_types_follow_rclcpp(tmp_path: Path) -> None:
    log = tmp_path / 'backend_input'
    log.mkdir()
    with pytest.raises(TypeError, match='voxel_leaf_size'):
        core.BackendPipeline({'bag_path': str(log), 'output_dir': str(tmp_path / 'o'),
                              'voxel_leaf_size': 1}, None).configure()  # an integer, not a double
    messages: list[tuple[str, str]] = []
    pipeline = core.BackendPipeline({'output_dir': str(tmp_path / 'o')},
                                    lambda level, msg: messages.append((level, msg)))
    assert not pipeline.configure()
    assert messages == [('ERROR', 'bag_path parameter is required')]
    with pytest.raises(ValueError, match='empty list'):
        core.BackendPipeline({'session_bag_paths': []}, None)
