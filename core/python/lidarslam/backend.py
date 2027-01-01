"""The graph_based_slam offline backend on a recorded backend input, without ROS 2.

Takes the parameter file of the ROS 2 runner (``graph_slam_offline_runner``, node name
``graph_based_slam``), reads the odometry and deskewed clouds (and, with ``use_gnss``, the
NavSatFix messages of ``gnss_topic``, the FluidPressure messages of ``barometer_topic`` and
``barometer_reference_topic``, and with ``imu_smoothing`` or ``odometry_health_gate_use_imu`` the Imu
messages of ``offline_imu_topic``) of a backend-input log with
:mod:`lidarslam.io` in log-time order, and runs the shared pipeline
(``graphslam::offline::OfflinePipeline``): submaps, loop search, pose graph, refinement and the
same output files, byte for byte, as the ROS 2 runner.
"""

from __future__ import annotations

from dataclasses import replace
from pathlib import Path
from typing import Any, Callable, Iterable

from lidarslam import _core
from lidarslam.extension import as_extensions, DROP, Extension
from lidarslam.io import FLUID_PRESSURE, IMU, NAV_SAT_FIX, ODOMETRY, POINT_CLOUD2, SensorLog
from lidarslam.params import (
    load_parameters as _load_parameters, overridden_names, warn_unread_overrides)

NODE_NAME = 'graph_based_slam'


def barometer_handlers(pipeline: Any, types: dict[str, str | None]) -> dict[str, Callable[[Any], None]]:
    """The backend's barometer topics that a log with these topic types has, and what takes them.

    Raises KeyError when ``barometer_topic`` or ``barometer_reference_topic`` is set and the log
    has no FluidPressure topic of that name: its floors would silently be those of the pose heights.
    """
    handlers = {}
    for name, topic, add in (
            ('barometer_topic', pipeline.barometer_topic, pipeline.add_barometer),
            ('barometer_reference_topic', pipeline.barometer_reference_topic,
             pipeline.add_barometer_reference)):
        if not topic:
            continue
        if types.get(topic) != FLUID_PRESSURE:
            raise KeyError(f'{name} {topic}: not a {FLUID_PRESSURE} topic of the log')
        handlers[topic] = add
    return handlers


def load_parameters(*paths: str | Path) -> dict[str, Any]:
    """The ``graph_based_slam`` parameters of ROS 2 parameter files (later files override)."""
    return _load_parameters(paths, node=NODE_NAME)


def run(log_path: str | Path, params: dict[str, Any], out_dir: str | Path | None = None,
        log: Callable[[str, str], None] | None = None,
        extensions: Iterable[Extension] | None = None) -> dict[str, Any]:
    """Runs the backend on a backend-input log; returns a summary of the run.

    ``params`` are the runner's parameters (:func:`load_parameters`); ``bag_path`` is set to
    ``log_path`` and, when given, ``output_dir`` to ``out_dir``. ``log(level, message)``
    receives the runner's messages (default: stderr). ``extensions``:
    :class:`lidarslam.extension.Extension` objects.
    """
    overrides = overridden_names(params)
    params = dict(params)
    params['bag_path'] = str(log_path)
    if out_dir is not None:
        params['output_dir'] = str(out_dir)
    Path(params.get('output_dir', '.')).mkdir(parents=True, exist_ok=True)

    pipeline = _core.BackendPipeline(params, log)
    if not pipeline.configure():
        raise RuntimeError('the backend could not be configured (see its log)')
    warn_unread_overrides(overrides, pipeline.requested_parameters, log)
    counts = {'odometry': 0, 'clouds': 0, 'gnss_fixes': 0, 'imu': 0, 'barometer': 0}
    with SensorLog(log_path) as sensor_log:
        types = {t.name: t.msgtype for t in sensor_log.topics()}
    extensions = as_extensions(extensions)
    extensions.start('backend', log_path, pipeline.output_dir, None, params, log)
    extra = extensions.topics(types, (pipeline.odometry_topic, pipeline.cloud_topic))
    with SensorLog(log_path, as_read=extra) as sensor_log:
        for topic, expected in ((pipeline.odometry_topic, ODOMETRY),
                                (pipeline.cloud_topic, POINT_CLOUD2)):
            if types.get(topic) != expected:
                raise KeyError(f'{topic}: not a {expected} topic of {log_path}')
        topics = [pipeline.odometry_topic, pipeline.cloud_topic]
        # As the ROS 2 runner: the fixes when the log has the topic (the backend warns when no
        # GNSS origin was set).
        if pipeline.uses_gnss and types.get(pipeline.gnss_topic) == NAV_SAT_FIX:
            topics.append(pipeline.gnss_topic)
        # The health gate goes without the gyro when the log has none, as in the ROS 2 runner.
        imu = pipeline.uses_imu and types.get(pipeline.imu_topic) == IMU
        if pipeline.uses_imu_smoothing and not imu:
            raise KeyError(f'imu_smoothing: offline_imu_topic {pipeline.imu_topic} is not a {IMU} topic of {log_path}')
        if imu:
            topics.append(pipeline.imu_topic)
        barometer = barometer_handlers(pipeline, types)
        topics.extend(barometer)
        extensions.attach(pipeline)
        pipeline.begin()
        for record in sensor_log.records({*topics, *extra}):
            if extensions.stopped:
                break
            if record.topic in extra:
                message = extensions.message(record)
                if message is DROP or record.topic not in topics:
                    continue
                record = replace(record, message=message)
            if record.topic == pipeline.odometry_topic:
                pipeline.add_odometry(record.message)
                counts['odometry'] += 1
            elif record.topic == pipeline.cloud_topic:
                pipeline.add_cloud(record.message)
                counts['clouds'] += 1
            elif imu and record.topic == pipeline.imu_topic:
                pipeline.add_imu(record.message)
                counts['imu'] += 1
            elif record.topic in barometer:
                barometer[record.topic](record.message)
                counts['barometer'] += record.topic == pipeline.barometer_topic
            else:
                pipeline.add_gnss_fix(record.message)
                counts['gnss_fixes'] += 1
    if not pipeline.finish():
        raise RuntimeError('the backend failed after reading the log (see its log)')
    return extensions.finish({
        'output_dir': pipeline.output_dir,
        'odometry_messages': counts['odometry'],
        'cloud_messages': counts['clouds'],
        'gnss_fixes': counts['gnss_fixes'],
        'imu_messages': counts['imu'],
        'barometer_messages': counts['barometer'],
    })
