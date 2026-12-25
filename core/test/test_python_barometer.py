"""Barometer floor evidence in the package's backend, on a synthetic backend input (CI smoke test).

The two laps of test_python_backend, whose odometry stays flat, as a walk through two
storeys with identical rooms: the barometer climbs 3 m during the first lap, which the odometry
does not see. Its heights must split the floors, refuse the loops between them, keep those within
a floor and give one map per floor.
"""

from __future__ import annotations

import math
from pathlib import Path

import pytest

lidarslam = pytest.importorskip('lidarslam')
core = pytest.importorskip('lidarslam._core')
if not hasattr(core, 'BackendPipeline') or not hasattr(core.BackendPipeline, 'add_barometer'):
    pytest.skip('lidarslam built without the barometer input', allow_module_level=True)

from lidarslam import backend  # noqa: E402
from lidarslam.io import FLUID_PRESSURE, SensorLog  # noqa: E402
from lidarslam.mapping import BackendInputWriter  # noqa: E402
from test_python_backend import _write_input  # noqa: E402
import yaml  # noqa: E402

FRAMES = 160
START = 1_700_000_000 * 10**9
PARAMS = {'registration_method': 'SMALL_GICP', 'gicp_max_correspondence_distance': 0.5,
          'ndt_num_threads': 1, 'voxel_leaf_size': 0.2, 'submap_distance_threshold': 1.5,
          'distance_loop_closure': 15.0, 'range_of_searching_loop_closure': 3.0,
          'offline_map_bundle': True, 'save_floor_maps': True, 'multi_floor_loop_gate': True}
BARO, BASE = '/baro/pressure', '/baro/base'
SCALE_M = 8.314462618 * 288.15 / (9.80665 * 0.0289644)


def _pressure(stamp: int, pascal: float) -> core.FluidPressure:
    msg = core.FluidPressure()
    msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(stamp, 10**9)
    msg.header.frame_id = 'baro'
    msg.fluid_pressure = pascal
    return msg


def _write_barometer_input(path: Path, weather_pa_per_s: float = 0.0) -> None:
    """The input of test_python_backend plus 20 Hz pressures of the robot and of a base station.

    ``weather_pa_per_s`` is a drift that both barometers see.
    """
    plain = path.parent / 'plain_input'
    if not plain.exists():
        _write_input(plain, FRAMES)
    out = BackendInputWriter(path)
    try:
        with SensorLog(plain) as sensor_log:
            pairs: dict[int, dict[str, object]] = {}
            for record in sensor_log.records():
                stamp = record.log_time_ns
                pair = pairs.setdefault(stamp, {})
                pair[record.topic] = record.message
                if len(pair) < 2:
                    continue
                for t in (stamp, stamp + 50_000_000):
                    sec = (t - START) * 1e-9
                    height = 3.0 * min(1.0, max(0.0, (sec - 4.0) / 1.5))
                    base = 101325.0 + weather_pa_per_s * sec
                    out.write_pressure(BASE, _pressure(t, base), t)
                    out.write_pressure(BARO, _pressure(t, base * math.exp(-height / SCALE_M)), t)
                out.write(pair['/rko_lio/frame'], pair['/rko_lio/odometry'], stamp)
    finally:
        out.close()


def _run(log: Path, out: Path, **params: object) -> tuple[dict, dict, list[str], str]:
    messages: list[tuple[str, str]] = []
    summary = backend.run(log, {**PARAMS, **params}, out,
                          log=lambda level, msg: messages.append((level, msg)))
    assert not [msg for level, msg in messages if level == 'ERROR']
    floors = yaml.safe_load((out / 'floors.yaml').read_text())
    loops = (out / 'loop_edges.csv').read_text().splitlines()[1:]
    return summary, floors, loops, '\n'.join(msg for _, msg in messages)


def _cross_storey(loops: list[str], climb: dict) -> list[str]:
    """The loop edges between a submap below the climb and one above it."""
    pairs = [(row, [int(v) for v in row.split(',')[:2]]) for row in loops]
    return [row for row, (a, b) in pairs
            if min(a, b) <= climb['kf_before'] and max(a, b) >= climb['kf_after']]


def test_barometer_tells_identical_storeys_apart(tmp_path: Path) -> None:
    log = tmp_path / 'backend_input'
    _write_barometer_input(log)

    # The odometry alone sees one floor, and the laps close loops onto each other.
    summary, floors, pose_loops, text = _run(log, tmp_path / 'pose')
    assert summary['barometer_messages'] == 0
    assert len(floors['levels']) == 1
    assert 'from pose heights' in text

    summary, floors, loops, text = _run(log, tmp_path / 'baro', barometer_topic=BARO)
    assert summary['barometer_messages'] == 2 * FRAMES
    assert 'submaps have a height' in text and 'from barometric heights' in text
    assert 'Multi-floor gate rejects loop candidate' in text
    assert len(floors['levels']) == 2
    climb = floors['transitions'][0]
    assert _cross_storey(pose_loops, climb) and loops and not _cross_storey(loops, climb)
    assert floors['levels'][1]['height_m'] - floors['levels'][0]['height_m'] == pytest.approx(
        3.0, abs=0.3)
    for level in floors['files']:
        assert (tmp_path / 'baro' / level['file']).stat().st_size > 0

    # The same input and parameters give the same files.
    _run(log, tmp_path / 'again', barometer_topic=BARO)
    for name in ('floors.yaml', 'trajectory_optimized.tum', 'map.pcd'):
        assert (tmp_path / 'baro' / name).read_bytes() == (tmp_path / 'again' / name).read_bytes()


def _heights(run: Path) -> list[float]:
    rows = (run / 'trajectory_optimized.tum').read_text().splitlines()
    return [float(row.split()[3]) for row in rows]


def test_height_correction_separates_the_storeys(tmp_path: Path) -> None:
    log = tmp_path / 'backend_input'
    _write_barometer_input(log)
    _, floors, _, _ = _run(log, tmp_path / 'off', barometer_topic=BARO)
    climb = floors['transitions'][0]
    off = _heights(tmp_path / 'off')
    assert abs(off[climb['kf_after']] - off[climb['kf_before']]) < 0.5

    _, floors, _, text = _run(
        log, tmp_path / 'on', barometer_topic=BARO, barometer_height_correction=True)
    assert '1 floor changes the odometry missed' in text
    on = _heights(tmp_path / 'on')
    assert on[climb['kf_after']] - on[climb['kf_before']] == pytest.approx(3.0, abs=0.3)

    _, _, _, text = _run(log, tmp_path / 'no_topic', barometer_height_correction=True)
    assert 'barometer_height_correction needs barometer_topic; disabled' in text

    _, _, _, text = _run(log, tmp_path / 'climb', barometer_topic=BARO,
                         barometer_height_correction=True, barometer_climb_correction=True)
    assert "climb was removed in" in text
    climb_removed = _heights(tmp_path / 'climb')
    assert climb_removed[climb['kf_after']] - climb_removed[climb['kf_before']] == pytest.approx(
        3.0, abs=0.3)

    _, _, _, text = _run(
        log, tmp_path / 'no_height', barometer_topic=BARO, barometer_climb_correction=True)
    assert 'barometer_climb_correction needs barometer_height_correction; disabled' in text


def test_reference_station_cancels_the_weather(tmp_path: Path) -> None:
    # 5 Pa/s falling: 6.7 m of false climb over the walk without the reference.
    log = tmp_path / 'backend_input'
    _write_barometer_input(log, weather_pa_per_s=-5.0)
    _, floors, _, text = _run(
        log, tmp_path / 'out', barometer_topic=BARO, barometer_reference_topic=BASE)
    assert 'from barometric heights' in text
    assert len(floors['levels']) == 2
    assert floors['levels'][1]['height_m'] - floors['levels'][0]['height_m'] == pytest.approx(
        3.0, abs=0.3)


def test_barometer_topics_are_checked(tmp_path: Path) -> None:
    log = tmp_path / 'backend_input'
    _write_barometer_input(log)
    with SensorLog(log) as sensor_log:
        topics = {t.name: (t.msgtype, t.count) for t in sensor_log.topics()}
        assert topics[BARO] == topics[BASE] == (FLUID_PRESSURE, 2 * FRAMES)
        first = next(iter(sensor_log.records([BARO])))
        assert first.message.fluid_pressure == pytest.approx(101325.0)
    with pytest.raises(KeyError, match='barometer_topic /no/such'):
        backend.run(log, dict(PARAMS, barometer_topic='/no/such'), tmp_path / 'out',
                    log=lambda level, msg: None)
