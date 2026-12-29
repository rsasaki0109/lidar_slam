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
#    copyright notice, this list of conditions and the following
#    disclaimer in the documentation and/or other materials provided
#    with the distribution.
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
# LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
# ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
# POSSIBILITY OF SUCH DAMAGE.

"""The parts of the lifelong node that need neither ROS nor the lidarslam core."""

import ctypes
from pathlib import Path
import subprocess
import sys
import threading
from types import SimpleNamespace

from lidarslam_lifelong.transforms import (level_scan, map_to_odom, matrix, near_points,
                                           pose_list, yaw)
from lidarslam_lifelong.worker import ImuBatches, Worker
import numpy as np
import pytest


def test_pose_lists_survive_the_matrix():
    rng = np.random.default_rng(3)
    turns = [[1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1], *rng.normal(size=(50, 4))]
    for q in turns:
        q = np.array(q, dtype=float) / np.linalg.norm(q)
        pose = [1.0, -2.0, 0.5, *q]
        again = np.array(pose_list(matrix(pose)))
        assert again[:3] == pytest.approx(pose[:3])
        assert abs(np.dot(again[3:], q)) == pytest.approx(1.0)


def test_map_to_odom_places_the_odometry_in_the_map():
    half = np.sqrt(0.5)
    pose = {'odometry': [2.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0],
            'map': [2.1, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0]}
    assert map_to_odom(pose, localized=True) is None  # not anchored: Nav2 has to wait
    assert map_to_odom(pose, localized=False)[:3, 3] == pytest.approx([0.1, 0.0, 0.0])
    pose['store_pose'] = [5.0, 7.0, 0.0, 0.0, 0.0, half, half]
    transform = map_to_odom(pose, localized=True)
    assert transform[:3, 3] == pytest.approx([5.0, 5.0, 0.0])
    assert yaw(pose_list(transform)[3:]) == pytest.approx(np.pi / 2)


def test_level_scan_has_heights_relative_to_the_base():
    half = np.sqrt(0.5)
    robot = matrix([5.0, 7.0, -0.7, 0.0, 0.0, half, half])  # where the map's floor is lower
    sensor = matrix([0.0, 0.0, 0.2, 0.0, 0.0, 0.0, 1.0])
    scan = level_scan(np.array([[1.0, 0.0, -0.5]], dtype='<f4'), robot, sensor)
    assert scan.dtype == np.dtype('<f4')
    assert scan[0] == pytest.approx([5.0, 8.0, -0.3])


def test_near_points_reads_only_the_ring_around_the_sensor():
    kind = np.dtype({'names': ['x', 'y', 'z', 't'], 'formats': ['<f4', '<f4', '<f4', '<f8'],
                     'offsets': [0, 4, 8, 18], 'itemsize': 26})  # as the Livox driver packs them
    cloud = np.zeros(5, dtype=kind)
    cloud['x'] = [0.1, 0.4, 0.0, 2.0, np.nan]
    cloud['z'] = [0.0, 0.0, 0.7, 0.0, 0.0]
    message = SimpleNamespace(
        width=5, height=1, point_step=26, is_bigendian=False, data=cloud.tobytes(),
        fields=[SimpleNamespace(name=n, offset=o, datatype=t)
                for n, o, t in (('x', 0, 7), ('y', 4, 7), ('z', 8, 7), ('t', 18, 8))])
    points = near_points(message, 0.3, 0.75)
    assert points.dtype == np.dtype('<f4')
    assert points == pytest.approx(np.array([[0.4, 0, 0], [0, 0, 0.7]]))


def test_worker_keeps_the_order_and_drops_old_scans():
    seen, errors, gate = [], [], threading.Event()
    worker = Worker(errors.append, limit=2)
    worker.request(gate.wait)
    for i in range(5):
        worker.post(seen.append, f'imu{i}')
        worker.scan(seen.append, i)
    last = worker.request(lambda: list(seen))
    gate.set()
    result = last.result(timeout=5)
    assert [s for s in result if isinstance(s, int)] == [3, 4]
    assert [s for s in result if isinstance(s, str)] == [f'imu{i}' for i in range(5)]
    assert worker.dropped_scans == 3 and not errors


def test_imu_is_held_until_a_scan_needs_it():
    sent = []
    imu = ImuBatches(sent.append, limit=4)
    for i in range(3):
        imu.add(i)
    assert sent == []
    imu.scan(1000)  # sends what is held; the scan covers 1000 to 1100
    assert sent == [[0, 1, 2]]
    imu.add(3)  # the scan waits: at once
    imu.add(4)
    assert sent[1:] == [[3], [4]]
    imu.registered(1099)
    imu.add(5)
    assert len(sent) == 3
    for i in range(6, 9):  # no scan for long: never more than the limit
        imu.add(i)
    assert sent[3:] == [[5, 6, 7, 8]]
    imu.add(9)
    imu.send()
    imu.send()
    assert sent[4:] == [[9]]


def test_imu_passes_while_a_scan_waits_that_overlaps_the_last_one():
    sent = []
    imu = ImuBatches(sent.append)
    imu.scan(1000)
    imu.registered(1103)
    imu.scan(1100)  # begins before the last scan ended
    imu.add(0)
    assert sent == [[0]]
    imu.registered(1203)
    imu.add(1)
    assert sent == [[0]]
    imu.scan(1300)
    imu.registered(1300)  # a sensor that stamps its scans at their end
    imu.add(2)
    assert sent == [[0], [1]]


def test_worker_reports_errors_and_goes_on():
    errors = []
    worker = Worker(errors.append)
    worker.scan(lambda: 1 / 0)
    with pytest.raises(KeyError):
        worker.request(lambda: {}['missing']).result(timeout=5)
    assert worker.request(lambda: 7).result(timeout=5) == 7
    assert isinstance(errors[0], ZeroDivisionError)


@pytest.mark.parametrize('small', ['false', 'true'])
def test_launch_file_loads_and_gives_the_backend_files_as_a_list(monkeypatch, small):
    pytest.importorskip('launch_ros')
    import ament_index_python.packages
    from launch import LaunchContext
    from launch.actions import DeclareLaunchArgument
    from launch.launch_description_sources import get_launch_description_from_python_launch_file
    from launch_ros.actions import Node
    from launch_ros.utilities import evaluate_parameters
    root = Path(__file__).resolve().parents[1]
    monkeypatch.setattr(ament_index_python.packages, 'get_package_share_directory',
                        lambda name: str(root))
    monkeypatch.delenv('MALLOC_ARENA_MAX', raising=False)
    description = get_launch_description_from_python_launch_file(
        str(root / 'launch' / 'lifelong.launch.py'))
    context = LaunchContext()
    context.launch_configurations.update(
        {name: f'/tmp/{name}' for name in ('store', 'out_dir', 'odometry_params_file',
                                           'backend_params_file', 'params_file')},
        small_computer=small)
    for entity in description.entities:
        if isinstance(entity, DeclareLaunchArgument):
            entity.execute(context)
    files = evaluate_parameters(context, next(
        entity for entity in description.entities
        if isinstance(entity, Node))._Node__parameters)
    values = files[2]
    assert values['backend_params_files'] == ('/tmp/backend_params_file',)
    assert values['use_sim_time'] is False
    settings = root / 'config' / 'small_computer.yaml'
    assert [str(file) for file in files[:2]] == [
        '/tmp/params_file', str(settings) if small == 'true' else '/tmp/params_file']
    assert context.launch_configurations['malloc_arenas'] == ('1' if small == 'true' else '0')


def test_settings_for_small_computers_are_parameters_that_are_off_by_default():
    yaml = pytest.importorskip('yaml')
    config = Path(__file__).resolve().parents[1] / 'config'
    default, small = (yaml.safe_load((config / name).read_text())['lidarslam_lifelong'][
        'ros__parameters'] for name in ('lifelong.yaml', 'small_computer.yaml'))
    assert small
    for name, value in small.items():
        assert not default[name] and type(default[name]) is type(value), name


def test_large_blocks_go_back_to_the_system_at_once():
    code = """if True:
        import ctypes, sys
        import numpy as np
        class Info(ctypes.Structure):
            _fields_ = [(n, ctypes.c_size_t) for n in (
                'arena', 'ordblks', 'smblks', 'hblks', 'hblkhd', 'usmblks', 'fsmblks',
                'uordblks', 'fordblks', 'keepcost')]
        libc = ctypes.CDLL(None)
        libc.mallinfo2.restype = Info
        if sys.argv[1] == 'on':
            from lidarslam_lifelong.memory import return_large_blocks
            assert return_large_blocks()
        np.ones(20_000_000, np.uint8)  # freed: raises glibc's own limit
        before = libc.mallinfo2().hblkhd
        kept = np.ones(10_000_000, np.uint8)
        print(int(libc.mallinfo2().hblkhd - before >= kept.nbytes))
    """
    if not hasattr(ctypes.CDLL(None), 'mallinfo2'):
        pytest.skip('needs glibc 2.33 or later')
    mapped = {mode: subprocess.run([sys.executable, '-c', code, mode], check=True, text=True,
                                   capture_output=True).stdout.split()[-1]
              for mode in ('off', 'on')}
    assert mapped == {'off': '0', 'on': '1'}
