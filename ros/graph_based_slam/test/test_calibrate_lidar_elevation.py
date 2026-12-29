# Copyright 2026 Sasaki
# All rights reserved.
#
# Software License Agreement (BSD 2-Clause Simplified License)
#
# Redistribution and use in source and binary forms, with or without
# modification, are permitted provided that the following conditions
# are met:
#
#  * Redistributions of source code must retain the above copyright
#    notice, this list of conditions and the following disclaimer.
#  * Redistributions in binary form must reproduce the above
#    copyright notice, this list of conditions and the following disclaimer
#    in the documentation and/or other materials provided with the distribution.
#
# THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
# "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
# LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
# FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
# COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
# INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
# BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
# LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
# CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
# LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY
# WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY
# OF SUCH DAMAGE.

"""Tests for scripts/calibrate_lidar_elevation.py on synthetic trajectories."""

import importlib.util
import json
from pathlib import Path
import sys
import types

import numpy as np

import pytest

ROOT = Path(__file__).resolve().parents[3]
SPEC = importlib.util.spec_from_file_location(
    'calibrate_lidar_elevation', ROOT / 'scripts/calibrate_lidar_elevation.py')
tool = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(tool)


def drive(offset, true_offset=0.7, laps=2.0, hill=0.0, sensitivity=0.027):
    """Circle of 100 m radius, driven at 1 m a sample; a climb linear in the offset error."""
    travel = np.arange(0.0, laps * 2 * np.pi * 100.0, 1.0)
    angle = travel / 100.0
    z = sensitivity * (true_offset - offset) * travel + hill * np.sin(angle)
    return np.stack([100 * np.cos(angle), 100 * np.sin(angle), z], axis=1)


def test_finds_the_offset_whatever_the_terrain():
    """Hills cancel between visits; the climb gives the offset."""
    runs = {o: drive(o, hill=8.0) for o in (0.0, 0.5)}
    report = tool.calibrate(runs, 10.0, 100.0, 20)
    assert report['lidar_elevation_offset_deg'] == pytest.approx(0.7, abs=0.01)
    assert report['range_deg'] == pytest.approx([0.7, 0.7], abs=0.02)
    assert report['sensitivity_per_deg'] == pytest.approx(-0.027, abs=1e-3)


def test_a_true_offset_of_zero_and_a_negative_one():
    """Beams that read right, or low."""
    for true in (0.0, -0.4):
        report = tool.calibrate({o: drive(o, true) for o in (0.0, 0.7)}, 10.0, 100.0, 20)
        assert report['lidar_elevation_offset_deg'] == pytest.approx(true, abs=0.01)


def test_a_stop_is_not_counted_as_many_revisits():
    """Revisits are counted by distance, not by scan."""
    path = drive(0.0)
    stopped = np.concatenate([path, np.repeat(path[-1:], 5000, axis=0)])
    assert len(tool.find_revisits(stopped, 10.0, 100.0)) == \
        len(tool.find_revisits(path, 10.0, 100.0))


def test_refuses_a_drive_without_revisits():
    """A course that never returns gives no estimate."""
    with pytest.raises(tool.CannotCalibrate, match='revisits'):
        tool.calibrate({o: drive(o, laps=0.8) for o in (0.0, 0.7)}, 10.0, 100.0, 20)


def test_refuses_when_the_offset_has_no_effect():
    """Two identical runs give no estimate."""
    with pytest.raises(tool.CannotCalibrate, match='does not read'):
        tool.calibrate({o: drive(0.0) for o in (0.0, 0.7)}, 10.0, 100.0, 20)


def test_command_line_on_finished_runs(tmp_path, capsys):
    """Two TUM files in, report out; exit code 2 without an estimate."""
    args = ['--out', str(tmp_path / 'out')]
    for offset in (0.0, 0.7):
        path = drive(offset, true_offset=0.3)
        tum = np.c_[np.arange(len(path)), path, np.tile([0, 0, 0, 1], (len(path), 1))]
        np.savetxt(tmp_path / f'{offset}.tum', tum)
        args += ['--trajectory', f'{offset}={tmp_path / f"{offset}.tum"}']
    assert tool.main(args) == 0
    assert 'lidar_elevation_offset_deg: 0.30' in capsys.readouterr().out
    report = json.loads((tmp_path / 'out/report.json').read_text())
    assert report['lidar_elevation_offset_deg'] == pytest.approx(0.3, abs=0.01)
    assert tool.main(args + ['--min-revisits', '100000']) == 2


def test_imu_pitch_on_finished_runs(tmp_path, capsys):
    """The IMU's pitch from two runs of a vehicle that drives along y of its base frame."""
    args = ['--what', 'imu-pitch', '--out', str(tmp_path / 'out')]
    for degrees in (-0.5, 0.5):
        path = drive(degrees, true_offset=-0.3, sensitivity=-0.018)
        half = np.arange(len(path)) / 100.0 / 2.0  # x points out of the circle, y along it
        level = np.zeros((len(path), 2))
        tum = np.c_[np.arange(len(path)), path, level, np.sin(half), np.cos(half)]
        np.savetxt(tmp_path / f'{degrees}.tum', tum)
        args.append(f'--trajectory={degrees}={tmp_path / f"{degrees}.tum"}')
    assert tool.main(args + ['--forward', 'y']) == 0
    assert 'imu_pitch_deg: -0.30' in capsys.readouterr().out
    assert tool.main(args) == 2
    assert 'try --forward=y' in capsys.readouterr().err


def test_pitched_extrinsic_lifts_the_nose():
    """Nose-up in the base frame, on top of a mounting that is there, position kept."""
    def matrix(q):
        x, y, z, w = q
        return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                         [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                         [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])
    mounting = [0.0, 0.0, np.sin(0.4), np.cos(0.4), 0.1, 0.2, -0.28]
    for forward, ahead in tool.FORWARD.items():
        turned = tool.pitched_extrinsic(mounting, 2.0, forward)
        change = matrix(turned[:4]) @ matrix(mounting[:4]).T
        assert (change @ [*ahead, 0.0])[2] == pytest.approx(np.sin(np.radians(2.0)))
        assert turned[4:] == mounting[4:]
    assert tool.pitched_extrinsic([0, 0, 0, 1, 0, 0, 0], -0.5, 'y')[0] == \
        pytest.approx(-0.004363, abs=1e-6)


def test_refuses_an_odometry_that_does_not_know_the_option(tmp_path, monkeypatch):
    """An older lidarslam drops the option with a warning; its climb gives a wrong angle."""
    def fake_drive(_, params, on_output):
        on_output({'time_ns': 0, 'pose': [0, 0, 0, 0, 0, 0, 1]}, {})
        driver = types.SimpleNamespace(unused_parameters=[tool.SUBTRACT_MOTION])
        return {'driver': driver}
    odometry = types.ModuleType('lidarslam.odometry')
    odometry.drive = fake_drive
    odometry.load_parameters = lambda _: {tool.IMU_EXTRINSIC: [0, 0, 0, 1, 0, 0, 0]}
    monkeypatch.setitem(sys.modules, 'lidarslam', types.ModuleType('lidarslam'))
    monkeypatch.setitem(sys.modules, 'lidarslam.odometry', odometry)
    out = tmp_path / 'run.tum'
    with pytest.raises(RuntimeError, match='does not know'):
        tool.run_odometry('log', 'params', 0.5, out, tool.IMU_PITCH, 'y')
    assert not out.exists()
    assert tool.run_odometry('log', 'params', 0.5, out).shape == (1, 7)
