"""Extensions (lidarslam.extension): the hooks in odometry, map, live and backend, and loop proposals."""

from __future__ import annotations

import json
from pathlib import Path

import pytest

lidarslam = pytest.importorskip('lidarslam')
np = pytest.importorskip('numpy')
core = pytest.importorskip('lidarslam._core')
if not (hasattr(core, 'OdometryDriver') and hasattr(core, 'BackendPipeline')):
    pytest.skip('lidarslam built without the frontend or the backend', allow_module_level=True)

from lidarslam import __main__ as cli, backend, extension, live, mapping, odometry  # noqa: E402
from lidarslam.extension import DROP, Extension, Loop  # noqa: E402
from test_python_backend import _digests, _write_input  # noqa: E402
from test_python_mapping import ODOMETRY_PARAMS  # noqa: E402
from test_python_odometry import _write_log, M, TS  # noqa: E402

BACKEND_PARAMS = {'registration_method': 'SMALL_GICP', 'ndt_num_threads': 1, 'submap_distance_threshold': 0.0}
NO_SEARCH = {**BACKEND_PARAMS, 'submap_distance_threshold': 1.5, 'range_of_searching_loop_closure': 0.0}


def _quiet(level: str, message: str) -> None:
    pass


@pytest.fixture(scope='module')
def log(tmp_path_factory) -> Path:
    path = tmp_path_factory.mktemp('extension') / 'log'
    _write_log(path)
    return path


@pytest.fixture(scope='module')
def drifted(tmp_path_factory) -> Path:
    """Two laps of a room, 0.8 m of height drift in the second."""
    path = tmp_path_factory.mktemp('extension') / 'backend_input'
    _write_input(path, drift=lambda lap: 0.8 * max(0.0, lap - 1.0))
    return path


class Watch(Extension):
    """Counts the calls and changes nothing."""

    def __init__(self) -> None:
        self.calls: dict[str, int] = {}
        self.order: list[str] = []

    def _count(self, name: str) -> None:
        self.calls[name] = self.calls.get(name, 0) + 1
        self.order.append(name)

    def start(self) -> None:
        self._count('start')

    def on_imu(self, imu):
        self._count('imu')

    def on_scan(self, scan):
        self._count('scan')

    def on_odometry(self, output):
        self._count('odometry')

    def on_pose(self, pose):
        self._count('pose')

    def propose_loops(self, submaps, loops, points):
        self._count('propose')
        assert [s.index for s in submaps] == list(range(len(submaps)))
        assert points(0).shape[1] == 3 and len(points(0)) > 100
        self.points = points
        return []

    def finish(self, summary):
        assert (self.run.out / 'trajectory_optimized.tum').is_file()
        return dict(self.calls)


def test_watching_changes_nothing(log: Path, tmp_path: Path) -> None:
    mapping.run(log, ODOMETRY_PARAMS, BACKEND_PARAMS, tmp_path / 'plain', log=_quiet)
    watch = Watch()
    summary = mapping.run(log, ODOMETRY_PARAMS, BACKEND_PARAMS, tmp_path / 'watched', log=_quiet,
                          extensions=[watch])
    calls = summary['extensions']['Watch']
    assert calls == {'start': 1, 'imu': summary['imu_messages'], 'scan': summary['lidar_messages'],
                     'odometry': summary['frames'], 'propose': 1}  # poses: no causal_trajectory_output
    assert watch.order[0] == 'start' and watch.order[-1] == 'propose'
    plain, watched = _digests(tmp_path / 'plain'), _digests(tmp_path / 'watched')
    assert watched.pop('proposed_loop_edges.csv')
    assert watched.pop('odometry_run_report.json') and plain.pop('odometry_run_report.json')
    assert watched == plain
    with pytest.raises(RuntimeError, match='during the call only'):
        watch.points(0)

    summary = live.replay(log, ODOMETRY_PARAMS, BACKEND_PARAMS, tmp_path / 'live', log=_quiet, extensions=[Watch()])
    assert summary['extensions']['Watch'] == {**calls, 'pose': summary['live_poses']}
    assert (tmp_path / 'live/map.pcd').read_bytes() == (tmp_path / 'plain/map.pcd').read_bytes()


@pytest.mark.parametrize('command', ['odometry', 'map', 'live'])
def test_scans_are_changed_and_dropped(log: Path, tmp_path: Path, command: str) -> None:
    class Far(Extension):
        def __init__(self):
            self.scans = 0
            self.points = []

        def on_scan(self, scan):
            self.scans += 1
            if self.scans == 5:
                return DROP
            points = extension.xyz(scan)
            kept = extension.select(scan, np.linalg.norm(points, axis=1) > 2.0)
            np.testing.assert_array_equal(kept.field('x'), points[np.linalg.norm(points, axis=1) > 2.0, 0])
            assert [f.name for f in kept.fields] == [f.name for f in scan.fields]
            return kept

        def on_odometry(self, output):
            scan = output.get('deskewed_scan')
            if scan is not None:
                self.points.append(np.linalg.norm(np.reshape(scan, (-1, 3)), axis=1).min())

    def run(name, extensions):
        if command == 'odometry':
            return odometry.run(log, ODOMETRY_PARAMS, tmp_path / name, extensions=extensions)
        call = mapping.run if command == 'map' else live.replay
        return call(log, ODOMETRY_PARAMS, BACKEND_PARAMS, tmp_path / name, log=_quiet, extensions=extensions)

    plain, far = run('plain', None), Far()
    changed = run('changed', [far])
    assert far.scans == plain['lidar_messages'] == changed['lidar_messages'] + 1
    if command != 'odometry':
        assert min(far.points) > 1.8


def test_topics_replacement_and_stop(tmp_path: Path) -> None:
    """Messages of other topics, also of types the package does not know; stop ends the log early."""
    from rosbags.rosbag2 import Reader, StoragePlugin, Writer
    plain, log = tmp_path / 'plain', tmp_path / 'log'
    _write_log(plain)
    string, pressure = 'std_msgs/msg/String', 'sensor_msgs/msg/FluidPressure'
    with Reader(plain) as reader, Writer(log, version=8, storage_plugin=StoragePlugin.MCAP) as writer:
        copies = {c.id: writer.add_connection(c.topic, c.msgtype, typestore=TS) for c in reader.connections}
        note = writer.add_connection('/note', string, typestore=TS)
        baro = writer.add_connection('/baro', pressure, typestore=TS)
        for k, (connection, stamp, raw) in enumerate(reader.messages()):
            if k % 50 == 0:
                writer.write(note, stamp, TS.serialize_cdr(M[string](data=f'{k}'), string))
            sec, nsec = divmod(stamp, 10**9)
            writer.write(baro, stamp, TS.serialize_cdr(M[pressure](
                header=M['std_msgs/msg/Header'](stamp=M['builtin_interfaces/msg/Time'](sec=sec, nanosec=nsec),
                                                frame_id='baro'), fluid_pressure=101325.0, variance=0.0), pressure))
            writer.write(copies[connection.id], stamp, raw)

    class Notes(Extension):
        def __init__(self, stop_at=None):
            self.notes, self.pressures, self.stop_at = [], 0, stop_at

        def topics(self, available):
            assert available['/note'] == string
            return ['/note', '/baro']

        def on_message(self, topic, message, log_time_ns):
            if topic == '/note':
                self.notes.append(message.data)
                if message.data == self.stop_at:
                    self.run.stop('seen enough')
                return None
            self.pressures += 1
            return DROP if self.pressures % 2 else None

        def finish(self, summary):
            return {'notes': np.int64(len(self.notes))}

    params = {**BACKEND_PARAMS, 'barometer_topic': '/baro'}
    for call in (mapping.run, live.replay):
        notes = Notes()
        summary = call(log, ODOMETRY_PARAMS, params, tmp_path / call.__module__, log=_quiet, extensions=[notes])
        assert notes.notes[:3] == ['0', '50', '100'] and summary['extensions'] == {'Notes': {'notes': len(notes.notes)}}
        if call is mapping.run:
            assert 0 < summary['barometer_messages'] == notes.pressures // 2
        full = summary['lidar_messages']
        stopped = call(log, ODOMETRY_PARAMS, params, tmp_path / f'{call.__module__}_stopped', log=_quiet,
                       extensions=[Notes('100')])
        assert stopped['stopped'] == 'seen enough' and 0 < stopped['lidar_messages'] < full
        assert (tmp_path / f'{call.__module__}_stopped/map.pcd').is_file()

    class Wrong(Extension):
        def __init__(self, topic):
            self.topic = topic

        def topics(self, available):
            return [self.topic]
    for topic, error in (('/none', KeyError), ('/points', ValueError)):
        with pytest.raises(error, match='Wrong.topics'):
            odometry.run(log, ODOMETRY_PARAMS, tmp_path / 'wrong', extensions=[Wrong(topic)])


class SamePlace(Extension):
    """Proposes the last submap and the one of the first lap nearest to it on the ground."""

    def __init__(self, yaw=0.0, radius=2.0, firm=False, to=None):
        self.turn = [0.0, 0.0, float(np.sin(yaw / 2)), float(np.cos(yaw / 2))]
        self.radius, self.firm, self.to = radius, firm, to

    def propose_loops(self, submaps, loops, points):
        assert loops == []
        last = submaps[-1]
        first = min(submaps[:len(submaps) // 2], key=lambda s: np.linalg.norm(s.pose[:2] - last.pose[:2]))
        self.pair = (first.index, last.index)
        yield Loop(last.index, first.index if self.to is None else self.to, [0.0, 0.0, 0.0, *self.turn],
                   self.radius, self.firm)


@pytest.mark.parametrize('firm', [False, True])
def test_proposed_loop_closes_the_drift(drifted: Path, tmp_path: Path, firm: bool) -> None:
    messages: list[str] = []
    same = SamePlace(firm=firm)
    backend.run(drifted, NO_SEARCH, tmp_path / 'on', log=lambda _, m: messages.append(m), extensions=[same])
    poses = np.loadtxt(tmp_path / 'on/trajectory_optimized.tum')
    first, last = same.pair
    assert abs(poses[last, 3] - poses[first, 3]) < 0.1
    assert any(f'Proposed loop {first}-{last}: registered' in m for m in messages)
    assert 'Proposed loops: 1 of 1 went into the graph' in messages
    # The accepted loop can be given again without the extension, as a firm one.
    backend.run(drifted, {**NO_SEARCH, 'added_loop_edges_path': str(tmp_path / 'on/proposed_loop_edges.csv')},
                tmp_path / 'again', log=_quiet)
    again = np.loadtxt(tmp_path / 'again/trajectory_optimized.tum')
    np.testing.assert_allclose(again, poses, atol=1e-6 if firm else 0.05)


def test_wrong_proposals(drifted: Path, tmp_path: Path) -> None:
    """A loop that does not fit is left out and the map is as without it; an impossible one ends the run."""
    backend.run(drifted, NO_SEARCH, tmp_path / 'off', log=_quiet)
    messages: list[tuple[str, str]] = []
    backend.run(drifted, NO_SEARCH, tmp_path / 'refused', log=lambda *m: messages.append(m),
                extensions=[SamePlace(yaw=1.6, radius=1.0)])
    assert any(level == 'WARN' and 'refused (' in m for level, m in messages)
    refused = _digests(tmp_path / 'refused')
    assert refused.pop('proposed_loop_edges.csv')
    assert refused == _digests(tmp_path / 'off')
    for bad in (SamePlace(to=100000), SamePlace(to=-1), SamePlace(radius=50.0), SamePlace(yaw=float('nan'))):
        with pytest.raises(ValueError, match='proposed loop .*two different submaps below'):
            backend.run(drifted, NO_SEARCH, tmp_path / 'bad', log=_quiet, extensions=[bad])


def test_errors_reach_the_caller(log: Path, drifted: Path, tmp_path: Path) -> None:
    class Broken(Extension):
        def propose_loops(self, submaps, loops, points):
            raise OSError('no model file')

    with pytest.raises(OSError, match='no model file'):
        backend.run(drifted, NO_SEARCH, tmp_path / 'a', log=_quiet, extensions=[Broken()])

    class WrongType(Extension):
        def on_scan(self, scan):
            return extension.xyz(scan)

    with pytest.raises(TypeError, match='WrongType.on_scan must return None, DROP or a PackedCloud'):
        odometry.run(log, ODOMETRY_PARAMS, tmp_path / 'b', extensions=[WrongType()])
    messages: list[str] = []
    backend.run(drifted, NO_SEARCH, tmp_path / 'c', log=lambda _, m: messages.append(m), extensions=[WrongType()])
    assert 'WrongType.on_scan is not called by `backend`' in messages


def test_command_line(log: Path, tmp_path: Path, capsys) -> None:
    import yaml
    params = tmp_path / 'params.yaml'
    params.write_text(yaml.safe_dump(ODOMETRY_PARAMS), encoding='utf-8')
    crop = Path(__file__).resolve().parents[2] / 'examples/extensions/crop_box.py'
    command = ['odometry', str(log), '--params', str(params), '--out', str(tmp_path / 'out'), '--extension', str(crop)]
    assert not cli.main([*command, '--extension-param', 'CropBox.low:=[-1, -1, -9]',
                         '--extension-param', 'CropBox.high:=[9, 9, 9]'])
    report = json.loads(capsys.readouterr().out)['extensions']['CropBox']
    assert report['removed_points'] > 0 and 0.0 < report['fraction'] < 1.0

    two = tmp_path / 'two.py'
    two.write_text('from lidarslam.extension import Extension\n'
                   'class A(Extension): pass\nclass B(Extension):\n    def __init__(self, x=1): self.x = x\n')
    assert extension.load([f'{two}:B'], ['B.x:=5']).items[0].x == 5
    for specs, options, error, text in (
            ([str(two)], [], ValueError, '2 Extension classes; name one'),
            ([f'{two}:C'], [], ValueError, 'C is not an Extension class'),
            ([f'{two}:A'], ['B.x:=5'], ValueError, 'no extension B'),
            ([f'{two}:B'], ['x:=5'], ValueError, 'expected Class.name'),
            ([f'{two}:B'], ['B.y:=5'], TypeError, "'y'"),
            ([str(tmp_path / 'none.py')], [], FileNotFoundError, 'none.py')):
        with pytest.raises(error, match=text):
            extension.load(specs, options)


def test_keep_going_switches_a_broken_extension_off():
    class Breaks(Extension):
        calls = 0

        def on_scan(self, scan):
            self.calls += 1
            raise RuntimeError('broken')

        def propose_loops(self, submaps, loops, points):
            yield Loop(0, 1)
            raise RuntimeError('broken')

    class Counts(Extension):
        scans = 0

        def on_scan(self, scan):
            self.scans += 1

    breaks, counts, lines = Breaks(), Counts(), []
    extensions = extension.Extensions([breaks, counts], keep_going=True)
    extensions.start('live', None, '.', log=lambda level, text: lines.append((level, text)))
    scan = core.PackedCloud()
    assert extensions.scan(scan) is scan
    assert extensions.scan(scan) is scan
    assert (breaks.calls, counts.scans) == (1, 2)
    assert [level for level, _ in lines] == ['ERROR']
    assert 'Breaks.on_scan failed and is switched off: RuntimeError: broken' in lines[0][1]
    # A half-finished list of proposals is not used.
    extensions = extension.Extensions([Breaks()], keep_going=True)
    extensions.start('extension_node', None, '.', log=lambda *line: None)
    assert extension.LiveLoops(extensions).propose() == []
    assert not extensions
    # Without keep_going the run ends.
    extensions = extension.Extensions([Breaks()])
    extensions.start('live', None, '.')
    with pytest.raises(RuntimeError, match='broken'):
        extensions.scan(scan)


def test_live_loops_ask_for_each_pair_once():
    class FirstAndLast(Extension):
        def propose_loops(self, submaps, loops, points):
            self.seen = (len(submaps), loops, points(submaps[-1].index)[0].tolist())
            return [Loop(submaps[-1].index, 0, search_radius_m=1.0), Loop(0, 1)]

    item = FirstAndLast()
    extensions = extension.Extensions([item])
    extensions.start('extension_node', None, '.', log=lambda *line: None)
    live = extension.LiveLoops(extensions)
    for i in range(3):
        live.add(i, float(i), [i, 0, 0, 0, 0, 0, 1], np.full((4, 3), i))
    assert [(loop.from_, loop.to) for loop in live.propose()] == [(2, 0), (0, 1)]
    assert item.seen == (3, [], [2.0, 2.0, 2.0])
    assert live.propose() == []
    live.add(3, 3.0, [3, 0, 0, 0, 0, 0, 1], np.full((4, 3), 3.5))
    live.add_loops([(2, 0)])
    live.add_loops([])  # a message from before that loop
    assert [(loop.from_, loop.to, loop.search_radius_m) for loop in live.propose()] == [(3, 0, 1.0)]
    assert item.seen == (4, [(0, 2)], [3.5, 3.5, 3.5])
    assert live.points(1).tolist() == [[1.0] * 3] * 4
    with pytest.raises(ValueError, match='no submap 9'):
        live.points(9)
