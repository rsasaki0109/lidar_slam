"""Extensions: your own code beside the odometry and the backend, without changing either.

An extension is a class in a Python file. ``odometry``, ``map``, ``live`` and ``backend`` load it with
``--extension FILE.py`` (or ``package.module``; ``:Class`` when there are several classes), and give its
constructor the ``--extension-param Class.name:=value`` arguments::

    from lidarslam.extension import DROP, Extension, Loop

    class SkipEverySecondScan(Extension):
        def __init__(self, first=0):
            self.count = first

        def on_scan(self, scan):
            self.count += 1
            return DROP if self.count % 2 else None

Every method is optional; :class:`Extension` says when each is called. They are called in the thread that
reads the log, one after the other, so with the same log and a deterministic extension the output is the
same each time, and a slow one slows the run (``live --realtime`` then falls behind). An exception ends
the run. Without an extension nothing changes.
"""

from __future__ import annotations

import dataclasses
import importlib
import importlib.util
import inspect
import json
import sys
import tempfile
import traceback
from pathlib import Path
from typing import Any, Callable, Iterable, Sequence

import numpy as np

from lidarslam import _core


class _Drop:
    def __repr__(self) -> str:
        return 'DROP'

    def __bool__(self) -> bool:
        raise TypeError('compare with "is DROP"')


# Returned by on_scan, on_imu or on_message: the message goes no further.
DROP = _Drop()


@dataclasses.dataclass(frozen=True)
class Submap:
    """A submap in :meth:`Extension.propose_loops`: its index and pose by the odometry."""

    index: int
    stamp_sec: float
    pose: np.ndarray  # [x, y, z, qx, qy, qz, qw]


@dataclasses.dataclass(frozen=True)
class Loop:
    """Two submaps that see the same place, for :meth:`Extension.propose_loops`.

    ``pose`` is roughly that of ``to`` in the frame of ``from_``, ``[x, y, z, qx, qy, qz, qw]``. The scans
    around both are registered within ``search_radius_m`` (at most 20) of it, and the loop is left out with
    a warning when they do not fit. 0 takes the pose as given, without a check. ``firm`` loops are weighted
    as one a person added: no robust kernel, and ``loop_prune_inconsistent`` does not remove them.
    """

    from_: int
    to: int
    pose: Sequence[float] = (0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0)
    search_radius_m: float = 2.0
    firm: bool = False


@dataclasses.dataclass
class Run:
    """The run an extension takes part in."""

    command: str  # 'odometry', 'map', 'live' or 'backend'
    log_path: Path | None  # None for a live.Session without a log
    out: Path
    odometry_params: dict[str, Any]  # copies: changing them has no effect
    backend_params: dict[str, Any]
    _log: Callable[[str, str], None] | None = None
    node: Any = None  # the rclpy node, in a ROS 2 node (docs/extensions.md says which thread calls what)
    stopped: str | None = None

    def log(self, level: str, message: str) -> None:
        """A line in the backend's log (stderr by default); level 'INFO', 'WARN' or 'ERROR'."""
        if self._log is not None:
            self._log(level, message)
        else:
            print(f'[{level}] {message}', file=sys.stderr)

    def stop(self, reason: str) -> None:
        """Read the log no further, and finish with what was read (a live.Session ignores it)."""
        if self.stopped is None:
            self.stopped = reason
            self.log('WARN', f'stopped by an extension: {reason}')


class Extension:
    """Base class. ``self.run`` is the :class:`Run` from :meth:`start` on."""

    run: Run

    def start(self) -> None:
        """Before the first message."""

    def topics(self, available: dict[str, str]) -> Iterable[str]:
        """More topics of the log to read, for :meth:`on_message`; ``available`` maps topics to types."""
        return ()

    def on_message(self, topic: str, message: Any, log_time_ns: int) -> Any:
        """A message of one of :meth:`topics`, in the order of the log.

        PointCloud2, Imu, NavSatFix, FluidPressure and Odometry come as ``lidarslam._core`` types, others as
        the ``rosbags`` library's. If the run itself reads the topic (``gnss_topic``, say), the return
        value counts as in :meth:`on_scan`. The LiDAR's and the IMU's have their own methods.
        """

    def on_imu(self, imu: Any) -> Any:
        """A ``_core.ImuSample`` before the odometry gets it; the return value as in :meth:`on_scan`."""

    def on_scan(self, scan: Any) -> Any:
        """A ``_core.PackedCloud`` before the odometry gets it.

        Return None to keep it (changes to ``scan`` itself count), another scan to use that instead, or
        ``DROP``. :func:`xyz` and :func:`select` help.
        """

    def on_odometry(self, output: dict[str, Any]) -> None:
        """A registered scan.

        ``time_ns``, ``pose`` [x, y, z, qx, qy, qz, qw], ``velocity``, ``angular_velocity``, their covariances
        and, except with ``odometry``, ``deskewed_scan`` (n x 3, in the LiDAR's frame).
        """

    def on_pose(self, pose: dict[str, Any]) -> None:
        """The corrected pose of a scan as a live system has it.

        ``stamp_sec``, ``odometry``, ``map``, ``new_submap``, ``submaps``, ``corrections_applied``. In ``map``
        and ``backend`` only with ``causal_trajectory_output``.
        """

    def propose_loops(self, submaps: list[Submap], loops: list[tuple[int, int]],
                      points: Callable[[int], np.ndarray]) -> Iterable[Loop]:
        """Loops the search did not find; called once, after the last message, before the pose graph.

        ROS 2's extension_node calls it again and again during the drive; a pair proposed before is ignored.
        ``loops`` are the submap pairs found, ``points(index)`` a submap's scan (n x 3, in its frame). What
        is accepted is in ``proposed_loop_edges.csv``, which ``added_loop_edges_path`` takes.
        """
        return ()

    def finish(self, summary: dict[str, Any]) -> dict[str, Any] | None:
        """After the outputs are written. A returned dict goes to ``summary['extensions'][Class]``, as JSON."""


_HOOKS = {
    'odometry': {'topics', 'on_message', 'on_imu', 'on_scan', 'on_odometry'},
    'map': {'topics', 'on_message', 'on_imu', 'on_scan', 'on_odometry', 'on_pose', 'propose_loops'},
    'backend': {'topics', 'on_message', 'on_pose', 'propose_loops'},
}
_HOOKS['live'] = _HOOKS['map']
_HOOKS['extension_node'] = {'propose_loops'}  # ros/graph_based_slam/scripts/extension_node.py


class Extensions:
    """The extensions of a run, called in the order given.

    ``keep_going``: an extension that raises is switched off with an error in the log, and the run goes on
    without it, for a robot that must not lose its position over it. Otherwise the run ends.
    """

    def __init__(self, items: Iterable[Extension] = (), keep_going: bool = False, node: Any = None):
        self.items = list(items)
        self.keep_going = keep_going
        self.node = node
        for item in self.items:
            if not isinstance(item, Extension):
                raise TypeError(f'{item!r} is not a lidarslam.extension.Extension')
        self.run: Run | None = None
        self._topics: list[tuple[Extension, set[str]]] = []

    def __bool__(self) -> bool:
        return bool(self.items)

    def _with(self, hook: str) -> list[Extension]:
        return [e for e in self.items if getattr(type(e), hook) is not getattr(Extension, hook)]

    def _failed(self, item: Extension, hook: str, error: Exception) -> None:
        """In an except block: switches the extension off with ``keep_going``, else raises again."""
        if not self.keep_going:
            raise error
        self.items = [e for e in self.items if e is not item]
        self._topics = [(e, wanted) for e, wanted in self._topics if e is not item]
        where = traceback.extract_tb(error.__traceback__)[-1]
        self.run.log('ERROR', f'{type(item).__name__}.{hook} failed and is switched off: '
                              f'{type(error).__name__}: {error} ({where.filename}:{where.lineno})')

    def start(self, command: str, log_path: str | Path | None, out: str | Path,
              odometry_params: dict[str, Any] | None = None, backend_params: dict[str, Any] | None = None,
              log: Callable[[str, str], None] | None = None) -> None:
        if not self.items:
            return
        self.run = Run(command, None if log_path is None else Path(log_path), Path(out),
                       dict(odometry_params or {}), dict(backend_params or {}), log, self.node)
        called = _HOOKS[command]
        if self.node is not None:
            called = called - {'topics', 'on_message'}  # no log: it subscribes with self.run.node
        for hook in sorted(_HOOKS['map'] - called):
            for item in self._with(hook):
                self.run.log('WARN', f'{type(item).__name__}.{hook} is not called by `{command}`')
        if command in ('map', 'backend') and not self.run.backend_params.get('causal_trajectory_output'):
            for item in self._with('on_pose'):
                self.run.log('WARN', f'{type(item).__name__}.on_pose needs causal_trajectory_output:=true')
        for item in self.items:
            item.run = self.run
            item.start()

    @property
    def stopped(self) -> bool:
        return self.run is not None and self.run.stopped is not None

    def topics(self, available: dict[str, str | None], sensors: Iterable[str] = ()) -> set[str]:
        """The topics of the log the extensions want; ``sensors`` are the LiDAR's and the IMU's."""
        self._topics = []
        for item in self._with('topics'):
            wanted = set(item.topics({name: msgtype or '' for name, msgtype in available.items()}))
            for topic in sorted(wanted):
                if topic not in available:
                    raise KeyError(f'{type(item).__name__}.topics: {topic} is not in the log')
                if topic in sensors:
                    raise ValueError(f'{type(item).__name__}.topics: {topic} is read by the run; '
                                     'use on_scan, on_imu, on_odometry or on_pose')
            self._topics.append((item, wanted))
        return set().union(*(wanted for _, wanted in self._topics))

    def _filter(self, items: list[Extension], hook: str, call: Callable[[Extension, Any], Any], message: Any) -> Any:
        for item in items:
            try:
                result = call(item, message)
                if result is DROP:
                    return DROP
                if result is not None and type(result) is not type(message):
                    raise TypeError(f'{type(item).__name__}.{hook} must return None, DROP or a '
                                    f'{type(message).__name__}, not a {type(result).__name__}')
            except Exception as error:
                self._failed(item, hook, error)
                continue
            if result is not None:
                message = result
        return message

    def message(self, record: Any) -> Any:
        """The message of a record after on_message, or DROP."""
        return self._filter([e for e, wanted in self._topics if record.topic in wanted], 'on_message',
                            lambda e, message: e.on_message(record.topic, message, record.log_time_ns),
                            record.message)

    def imu(self, imu: Any) -> Any:
        return self._filter(self._with('on_imu'), 'on_imu', lambda e, m: e.on_imu(m), imu) if self.items else imu

    def scan(self, scan: Any) -> Any:
        return self._filter(self._with('on_scan'), 'on_scan', lambda e, m: e.on_scan(m), scan) if self.items else scan

    def _tell(self, hook: str, value: Any) -> None:
        for item in list(self.items):
            try:
                getattr(item, hook)(value)
            except Exception as error:
                self._failed(item, hook, error)

    def odometry(self, output: dict[str, Any]) -> None:
        self._tell('on_odometry', output)

    def pose(self, pose: dict[str, Any]) -> None:
        self._tell('on_pose', pose)

    def _propose(self, submaps: Any, loops: Any, points: Callable[[int], np.ndarray]) -> list[tuple]:
        proposals = []
        for item in self._with('propose_loops'):
            try:
                found = item.propose_loops([Submap(i, stamp, np.array(pose)) for i, stamp, pose in submaps],
                                           [tuple(pair) for pair in loops], points)
                # A list: a generator that fails on its way leaves nothing behind.
                proposals += [(int(loop.from_), int(loop.to), [float(v) for v in loop.pose],
                               float(loop.search_radius_m), bool(loop.firm)) for loop in found or ()]
            except Exception as error:
                self._failed(item, 'propose_loops', error)
        return proposals

    def attach(self, pipeline: Any) -> None:
        """The hooks inside the backend; before ``pipeline.begin()``."""
        if self._with('propose_loops'):
            pipeline.set_loop_proposer(self._propose)
        if self._with('on_pose') and self.run is not None and self.run.command != 'live':
            pipeline.set_live_pose_listener(self.pose)

    def finish(self, summary: dict[str, Any]) -> dict[str, Any]:
        """Calls finish() and adds what they return to the summary."""
        if self.stopped:
            summary['stopped'] = self.run.stopped
        reports = {}
        for item in list(self.items):
            try:
                report = item.finish(summary)
            except Exception as error:
                self._failed(item, 'finish', error)
                continue
            if report is not None:
                name = type(item).__name__
                # The summary is printed as JSON.
                report = json.loads(json.dumps(
                    report, default=lambda v: v.tolist() if hasattr(v, 'tolist') else str(v)))
                reports[name if name not in reports else f'{name} {len(reports) + 1}'] = report
        if reports:
            summary['extensions'] = reports
        return summary


class LiveLoops:
    """Loop proposals during a drive whose backend runs elsewhere, such as ROS 2's graph_based_slam.

    Takes the submaps one by one and calls ``propose_loops`` with all of them. The scans wait in a file, so a
    long drive does not fill the memory.
    """

    def __init__(self, extensions: Extensions):
        self._extensions = extensions
        self._scans = tempfile.TemporaryFile()
        self._places: dict[int, tuple[int, int]] = {}
        self._submaps: list[tuple[int, float, list[float]]] = []
        self._asked: set[tuple[int, int]] = set()
        self.loops: list[tuple[int, int]] = []  # the pairs in the graph

    def __len__(self) -> int:
        return len(self._submaps)

    def add(self, index: int, stamp_sec: float, pose: Sequence[float], points: np.ndarray) -> None:
        """A submap with its odometry pose and its scan (n x 3) in its own frame."""
        data = np.ascontiguousarray(points, dtype=np.float32).tobytes()
        self._places[index] = (self._scans.seek(0, 2), len(data))
        self._scans.write(data)
        self._submaps.append((index, stamp_sec, [float(v) for v in pose]))

    def points(self, index: int) -> np.ndarray:
        if index not in self._places:
            raise ValueError(f'no submap {index}')
        start, size = self._places[index]
        self._scans.seek(start)
        return np.frombuffer(self._scans.read(size), dtype=np.float32).reshape(-1, 3)

    def add_loops(self, pairs: Iterable[Sequence[int]]) -> None:
        """Pairs that are in the graph. Those known already stay, so a list that is behind takes none back."""
        self.loops = sorted({*self.loops, *((int(min(pair)), int(max(pair))) for pair in pairs)})

    def propose(self) -> list[Loop]:
        """The loops the extensions propose now, without the pairs they proposed before."""
        new = []
        for from_, to, pose, radius, firm in self._extensions._propose(self._submaps, self.loops, self.points):
            pair = (min(from_, to), max(from_, to))
            if pair not in self._asked:
                self._asked.add(pair)
                new.append(Loop(from_, to, pose, radius, firm))
        return new


def as_extensions(extensions: 'Extensions | Iterable[Extension] | None') -> Extensions:
    return extensions if isinstance(extensions, Extensions) else Extensions(extensions or ())


def _module(name: str) -> Any:
    if not name.endswith('.py'):
        return importlib.import_module(name)
    path = Path(name).resolve()
    if not path.is_file():
        raise FileNotFoundError(f'--extension: no file {name}')
    spec = importlib.util.spec_from_file_location(f'lidarslam_extension_{path.stem}', path)
    module = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = module  # dataclasses and pickle look the module up
    spec.loader.exec_module(module)
    return module


def load(specs: Iterable[str], params: Iterable[str] = ()) -> Extensions:
    """The extensions of ``--extension`` and ``--extension-param`` options."""
    from lidarslam.params import apply_overrides
    options: dict[str, dict[str, Any]] = {}
    for name, value in apply_overrides({}, params).items():
        owner, dot, option = name.rpartition('.')
        if not dot:
            raise ValueError(f'--extension-param {name}: expected Class.name:=value')
        options.setdefault(owner, {})[option] = value
    items = []
    for spec in specs:
        name, colon, wanted = spec.rpartition(':')
        if not colon or wanted.endswith('.py') or not wanted.isidentifier():
            name, wanted = spec, ''
        module = _module(name)
        if wanted:
            found = [getattr(module, wanted, None)]
            if not (inspect.isclass(found[0]) and issubclass(found[0], Extension)):
                raise ValueError(f'--extension {spec}: {wanted} is not an Extension class of {name}')
        else:
            found = [c for c in vars(module).values() if inspect.isclass(c) and issubclass(c, Extension)
                     and c.__module__ == module.__name__]
            if len(found) != 1:
                raise ValueError(f'--extension {spec}: {name} has {len(found)} Extension classes'
                                 + (f'; name one, as {name}:{found[0].__name__}' if found else ''))
        try:
            items.append(found[0](**options.pop(found[0].__name__, {})))
        except TypeError as error:
            raise TypeError(f'--extension {spec}: {error}') from error
    if options:
        raise ValueError(f'--extension-param: no extension {", ".join(sorted(options))}')
    return Extensions(items)


def xyz(scan: Any) -> np.ndarray:
    """The points of a scan, n x 3, in the LiDAR's frame."""
    return np.column_stack([scan.field(axis) for axis in 'xyz'])


def select(scan: Any, keep: np.ndarray) -> Any:
    """The scan with the points where ``keep`` (n booleans) is true, with all their fields."""
    keep = np.asarray(keep)
    if keep.dtype != bool or keep.shape != (len(scan),):
        raise ValueError(f'keep must be {len(scan)} booleans')
    rows = np.frombuffer(scan.data, dtype=np.uint8).reshape(scan.height, scan.row_step)
    points = rows[:, :scan.width * scan.point_step].reshape(-1, scan.point_step)[keep]
    out = _core.PackedCloud()
    out.header = scan.header
    out.height, out.width = 1, len(points)
    out.fields = scan.fields
    out.is_bigendian = scan.is_bigendian
    out.point_step, out.row_step = scan.point_step, scan.point_step * len(points)
    out.is_dense = scan.is_dense
    out.data = points.copy()
    return out
