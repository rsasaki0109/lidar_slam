"""RKO-LIO odometry on a sensor log, without ROS 2.

Takes the same parameter file as the ROS 2 node (``ros__parameters`` layout or a flat mapping),
reads the log with :mod:`lidarslam.io` in log-time order, and runs the shared offline pipeline
(``rko_lio::driver::OfflineDriver``), which registers frames in the order the ROS 2 offline node
does. Writes the trajectory file of the node's ``dump_results`` and a full-precision CSV.
"""

from __future__ import annotations

import csv
from dataclasses import replace
import json
import math
from pathlib import Path
import sys
from typing import Any, Callable, Iterable

from lidarslam import _core
from lidarslam import depth_camera, ouster, run_report, setup_hint, velodyne
from lidarslam.extension import as_extensions, DROP, Extension, Extensions
from lidarslam.io import IMU, LIDAR_TYPES, POINT_CLOUD2, SensorLog
from lidarslam.params import load_parameters as _load_parameters

# Parameters of the ROS 2 offline node itself (bag reading, ROS plumbing); not driver parameters.
OFFLINE_NODE_ONLY = {
    'bag_path', 'gnss_topic', 'output_subscriber_timeout_sec', 'publisher_queue_depth',
    'async.max_lidar_buffer_size', 'async.output_publish_delay_ms', 'use_sim_time',
}

MAX_PRINTED_ISSUES = 3


def load_parameters(path: str | Path) -> dict[str, Any]:
    """Parameters from a ROS 2 parameter file (any node name) or a flat YAML mapping."""
    return _load_parameters(path)


def make_driver(params: dict[str, Any], velodyne_packets: bool = False) -> Any:
    """The RKO-LIO driver for the node's parameters (``params`` is changed: node-only names go).

    ``velodyne_packets``: the LiDAR topic is decoded from VelodyneScan packets.
    """
    buffer_size = int(params.get('async.max_lidar_buffer_size', 10))
    for name in OFFLINE_NODE_ONLY:
        params.pop(name, None)
    # The ROS 2 node's dump/output switches are not used here; callers write their own files.
    for name in ('dump_results', 'results_dir', 'run_name'):
        params.pop(name, None)
    if params.get('lidar_only'):
        # No IMU to name. Without extrinsics the base frame is the LiDAR's.
        params.setdefault('imu_topic', '')
        params.setdefault('extrinsic_lidar2base_quat_xyzw_xyz', [0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0])
    if velodyne_packets and not {'lidar_timestamps.force_absolute',
                                 'lidar_timestamps.force_relative'} & set(params):
        # The decoder's per-point time counts from the scan stamp, which RKO-LIO's automatic
        # check does not take when the first point is more than 1 ms after it.
        params['lidar_timestamps.force_relative'] = True
    driver = _core.OdometryDriver(params, buffer_size)
    for name in driver.unused_parameters:
        print(f'[lidarslam] parameter not used by the odometry: {name}', file=sys.stderr)
    return driver


def scan_without_times(message: Any) -> bool:
    """Whether a scan has no per-point time, as a depth camera's points, all measured at once."""
    return not {'t', 'timestamp', 'time', 'stamps', 'offset_time'} & {f.name for f in message.fields}


def choose_deskew(params: dict[str, Any], types: dict[str, str], log_path: str | Path) -> None:
    """Sets ``deskew: false`` when the scans have no per-point time: none would be registered.

    Not when ``deskew`` is set, nor with ``lidar_timestamps.azimuth_spin``, which gives the time.
    Depth images also get ``plane_odometry: true`` unless it is set: RKO-LIO's own registration
    slides with their narrow view (``docs/research/depth-camera-2026-12.md``).
    """
    topic = params.get('lidar_topic')
    if types.get(topic) == depth_camera.IMAGE and not params.get('lidar_only'):
        params.setdefault('plane_odometry', True)
    if 'deskew' in params or params.get('lidar_timestamps.azimuth_spin'):
        return
    why = 'depth images'
    if types.get(topic) == POINT_CLOUD2:
        with SensorLog(log_path) as log:
            first = next(iter(log.records([topic])), None)
        if first is None or not scan_without_times(first.message):
            return
        why = 'scans without point times (a spinning LiDAR needs lidar_timestamps.azimuth_spin)'
    elif types.get(topic) != depth_camera.IMAGE:
        return
    params['deskew'] = False
    print(f'[lidarslam] {topic}: {why}, taken as measured at once (deskew: false)', file=sys.stderr)


def choose_sensors(params: dict[str, Any], types: dict[str, str], log_path: str | Path) -> None:
    """Sets ``lidar_only`` when the log has no IMU, and checks the IMU topic otherwise.

    ``types``: message type by topic. A log with an IMU under another name than ``imu_topic`` is an
    error, not a run without an IMU, unless ``lidar_only`` asks for one.
    """
    if params.get('lidar_only') or types.get(params.get('imu_topic', '')) == IMU:
        return
    others = sorted(topic for topic, msgtype in types.items() if msgtype == IMU)
    if others or 'lidar_only' in params:
        raise KeyError(f'{params.get("imu_topic")}: not a {IMU} topic of {log_path}'
                       + (f' (it has {", ".join(others)})' if others else '')
                       + '; lidar_only: true runs without an IMU')
    params['lidar_only'] = True
    print(f'[lidarslam] {log_path} has no IMU: LiDAR-only odometry (heights and tilt drift more, and '
          'the map is level only if the sensor starts level)', file=sys.stderr)


def fill_extrinsics(params: dict[str, Any], log_path: str | Path) -> None:
    """An Ouster bag's own calibration, when the parameters give no extrinsics (lidarslam.ouster)."""
    found = ouster.fill_parameters(params, log_path)
    if found is not None:
        print(f'[lidarslam] LiDAR/IMU extrinsics from the Ouster metadata in the log: '
              f'lidar {found["lidar"]}, imu {found["imu"]} (about {found["base"]})', file=sys.stderr)


def drive(log_path: str | Path, params: dict[str, Any],
          on_output: Callable[[dict[str, Any], dict[str, Any]], None],
          passthrough: dict[str, Callable[[Any], None]] | None = None,
          on_imu: Callable[[Any], None] | None = None,
          extensions: Extensions | None = None) -> dict[str, Any]:
    """Runs the odometry over a log and hands each output to ``on_output(output, state)`` in order.

    ``state`` (also returned) holds the driver and counters: ``{'driver', 'imu_messages',
    'lidar_messages', 'lidar_frame_id', 'setup'}`` (``lidar_frame_id``: the header frame of the first
    LiDAR message; ``setup``: the :class:`lidarslam.setup_hint.Monitor` of the run). ``passthrough``
    maps other topics of the log to a callable that gets each of their messages as it is read, as
    the ROS 2 offline node republishes ``gnss_topic`` (topics the log lacks are skipped);
    ``on_imu`` gets each record of the odometry's own IMU topic before the odometry does. A
    ``velodyne_msgs/msg/VelodyneScan`` lidar_topic is decoded as velodyne_transform_node does, with
    the ``velodyne.*`` parameters (:mod:`lidarslam.velodyne`), an Image one is a depth camera's
    (:mod:`lidarslam.depth_camera`, ``depth_camera.*``). With ``lidar_only: true``, or a log
    without any IMU topic, the odometry runs on the LiDAR alone. ``plane_odometry: true`` is that
    registration with the IMU's help. ``extensions`` (started) see the messages before all of these.
    """
    extensions = extensions or Extensions()
    velodyne_settings, params = velodyne.split_parameters(params)
    depth_settings, params = depth_camera.split_parameters(params)
    skip_to_time = float(params.pop('skip_to_time', 0.0) or 0.0)
    fill_extrinsics(params, log_path)
    with SensorLog(log_path) as probe:
        types = {t.name: t.msgtype for t in probe.topics()}
    choose_sensors(params, types, log_path)
    choose_deskew(params, types, log_path)
    depth = types.get(params.get('lidar_topic')) == depth_camera.IMAGE
    setup = setup_hint.Monitor(params)
    driver = make_driver(params, types.get(params.get('lidar_topic')) == velodyne.VELODYNE_SCAN)

    result: dict[str, Any] = {'driver': driver, 'imu_messages': 0, 'lidar_messages': 0,
                              'lidar_frame_id': None, 'setup': setup}
    decoder = None
    if types.get(driver.lidar_topic) == velodyne.VELODYNE_SCAN:
        decoder = velodyne.Decoder.from_settings(velodyne_settings)
        setup.packets = True
        result['velodyne_calibration'] = str(decoder.calibration_path)
    sensors = [driver.lidar_topic] if driver.lidar_only else [driver.lidar_topic, driver.imu_topic]
    extra = extensions.topics(types, sensors)
    with SensorLog(log_path, velodyne=decoder, depth=(driver.lidar_topic, depth_settings) if depth else None,
                   as_read=extra) as log:
        if decoder is None and not depth and types.get(driver.lidar_topic) not in (POINT_CLOUD2, *LIDAR_TYPES):
            raise KeyError(f'{driver.lidar_topic}: not a {POINT_CLOUD2} topic of {log_path} '
                           f'(or {velodyne.VELODYNE_SCAN}, or {depth_camera.IMAGE} with depth)')
        passthrough = {topic: handler for topic, handler in (passthrough or {}).items()
                       if topic in types and topic not in sensors}
        start_ns = None
        for record in log.records({*sensors, *passthrough, *extra}):
            if extensions.stopped:
                break
            # The time to skip counts from the run's own first message, with or without extensions.
            if start_ns is None and (record.topic in sensors or record.topic in passthrough):
                start_ns = record.log_time_ns
            if skip_to_time > 0.0 and (start_ns is None or
                                       record.log_time_ns < start_ns + int(skip_to_time * 1e9)):
                continue
            if record.topic in extra:
                message = extensions.message(record)
            elif record.topic == driver.lidar_topic:
                message = extensions.scan(record.message)
            elif record.topic in sensors:
                message = extensions.imu(record.message)
            else:
                message = record.message
            if message is DROP:
                continue
            if message is not record.message:
                record = replace(record, message=message)
            if record.topic in passthrough:
                passthrough[record.topic](record)
            if record.topic not in sensors:
                continue
            if record.topic != driver.lidar_topic:
                if on_imu is not None:
                    on_imu(record)
                setup.add_imu(record.message)
                driver.add_imu(record.message)
                result['imu_messages'] += 1
            else:
                if result['lidar_frame_id'] is None:
                    result['lidar_frame_id'] = record.message.header.frame_id
                setup.add_lidar(record.message)
                driver.add_lidar(record.message)
                result['lidar_messages'] += 1
            for output in driver.take_outputs():
                setup.add_output(output)
                on_output(output, result)
                extensions.odometry(output)
    return result


def write_run_report(out: Path, run_name: str, log_path: str | Path, rows: list[list[Any]], speeds: list[float],
                     setup: setup_hint.Monitor) -> tuple[Path, list[dict[str, Any]], dict[str, Any]]:
    """What may have gone wrong: to ``<run_name>_run_report.json`` and, in plain words, to stderr.

    The issues of :mod:`lidarslam.run_report` (the browser app's run report) and whether the sensor
    setup looks wrong (:mod:`lidarslam.setup_hint`). ``rows``: ``[time_ns, *pose]`` per output.
    """
    times = [row[0] * 1e-9 for row in rows]
    issues = run_report.analyze(times, [row[1:4] for row in rows], [row[4:8] for row in rows], speeds)
    lines = [run_report.describe(i, times[0]) for i in issues]
    hint, hint_lines = setup_hint.report(setup, log_path, out)
    report_path = out / f'{run_name}_run_report.json'
    report_path.write_text(json.dumps({'issues': issues, 'lines': lines, 'setup': {**hint, 'lines': hint_lines}},
                                      indent=2) + '\n', encoding='utf-8')
    shown = lines[:MAX_PRINTED_ISSUES]
    if len(lines) > len(shown):
        shown.append(f'{len(lines) - len(shown)} more in {report_path}')
    command = setup_hint.command(hint, out)
    if command:
        hint_lines = [*hint_lines, f'find the cause: {command}']
    for line in shown + hint_lines:
        print(f'[lidarslam] check: {line}', file=sys.stderr)
    return report_path, issues, hint


def run(log_path: str | Path, params: dict[str, Any], out_dir: str | Path,
        run_name: str = 'odometry', extensions: Iterable[Extension] | None = None) -> dict[str, Any]:
    """The odometry of a log, its trajectory and run report in ``out_dir``; returns a summary.

    ``extensions``: :class:`lidarslam.extension.Extension` objects.
    """
    out = Path(out_dir)
    out.mkdir(parents=True, exist_ok=True)
    extensions = as_extensions(extensions)
    extensions.start('odometry', log_path, out, params)
    rows: list[list[Any]] = []
    speeds: list[float] = []

    def keep(output: dict[str, Any], _: dict[str, Any]) -> None:
        rows.append([output['time_ns'], *output['pose']])
        speeds.append(math.hypot(*output.get('velocity', (0.0, 0.0, 0.0))))
    result = drive(log_path, params, keep, extensions=extensions)
    driver = result['driver']
    tum = out / f'{run_name}_tum.txt'
    driver.write_tum(str(tum))
    with (out / f'{run_name}.csv').open('w', newline='', encoding='utf-8') as handle:
        writer = csv.writer(handle)
        writer.writerow(['time_ns', 'x', 'y', 'z', 'qx', 'qy', 'qz', 'qw'])
        for row in rows:
            writer.writerow([row[0], *(repr(float(v)) for v in row[1:])])
    report_path, issues, hint = write_run_report(out, run_name, log_path, rows, speeds, result['setup'])
    return extensions.finish({
        'tum': str(tum),
        'run_report': str(report_path),
        'issues': len(issues),
        'setup_suspect': hint['suspect'],
        'poses': len(rows),
        'lidar_only': driver.lidar_only,
        'imu_messages': result['imu_messages'],
        'lidar_messages': result['lidar_messages'],
        'dropped_trailing_frames': driver.pending_lidar_frames,
    })
