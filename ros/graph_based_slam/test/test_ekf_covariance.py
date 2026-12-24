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

"""Tests for the ROS-free parts of scripts/evaluate_ekf_covariance.py."""

import importlib.util
from pathlib import Path

import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[3]
SPEC = importlib.util.spec_from_file_location(
    'evaluate_ekf_covariance', ROOT / 'scripts/evaluate_ekf_covariance.py')
MODULE = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(MODULE)


def test_stamps_are_the_start_or_the_end_of_the_interval():
    """A scan's twist spans the time since the previous scan."""
    t = np.array([10, 20, 30])
    assert list(MODULE.stamps(t, 'start')) == [10, 20]
    assert list(MODULE.stamps(t, 'end')) == [20, 30]


def test_fixes_stop_during_outages_but_not_in_the_warm_up():
    """1 Hz fixes, with outages after the warm-up only."""
    t = np.arange(0.0, 180.0, 0.1) + 0.05
    due = [b for a, b in zip(t, t[1:]) if MODULE.fix_due(a, b, 60.0, 30.0, 0.0)]
    assert len([s for s in due if s < 60]) == 59
    assert len([s for s in due if 60 <= s < 120]) == 30
    assert not [s for s in due if 91 < s < 119]


def test_start_yaw_recovers_the_frame_rotation():
    """The heading of a rotated and shifted copy of the drive."""
    t = np.arange(0.0, 100.0, 0.1)
    p = np.stack([t, 5.0 * np.sin(t / 10.0), 0 * t], 1)
    c, s = np.cos(2.0), np.sin(2.0)
    q = p @ np.array([[c, s, 0], [-s, c, 0], [0, 0, 1]]) + [3.0, 4.0, 0.0]
    assert abs(MODULE.start_yaw(t, p, t[::10], q[::10]) - 2.0) < 1e-6


def test_consistent_errors_have_unit_nees():
    """Errors drawn from the covariance: NEES / 2 near 1 and 95 % in the ellipse."""
    rng = np.random.default_rng(0)
    cov = np.array([[0.5, 0.2], [0.2, 0.3]])
    e = rng.multivariate_normal([0, 0], cov, 4000)
    rows = np.column_stack([np.full(4000, 5.0), e, np.tile([0.5, 0.2, 0.3], (4000, 1))])
    (row,) = MODULE.summarize(rows)
    assert abs(row['nees'] - 1.0) < 0.06 and abs(row['in_95_percent'] - 0.95) < 0.015
    assert '| 95 % |' in MODULE.markdown({'1e-05': [row]})


def test_nll_is_lowest_for_the_true_covariance():
    """A covariance that is too large covers more, but scores worse; so does one too small."""
    e = np.random.default_rng(0).normal(0.0, 1.0, (4000, 2))
    rows = [MODULE.summarize(np.column_stack(
        [np.full(4000, 5.0), e, np.tile([v, 0.0, v], (4000, 1))]))[0] for v in (0.25, 1.0, 4.0)]
    assert rows[2]['in_95_percent'] > rows[1]['in_95_percent']
    assert rows[1]['nll'] < min(rows[0]['nll'], rows[2]['nll'])
    assert abs(rows[1]['nll'] - (1.0 + np.log(2.0 * np.pi))) < 0.05


def test_constant_covariance_is_the_median_of_each_axis():
    """One scan that saw no plane (1e6) does not move it."""
    cov = np.tile(np.diag([1.0, 2.0, 3.0, 4.0, 5.0, 6.0]), (5, 1, 1))
    cov[0] = np.eye(6) * 1e6
    fixed = MODULE.constant_covariance(cov.reshape(5, 36))
    assert np.array_equal(fixed, np.diag([1.0, 2.0, 3.0, 4.0, 5.0, 6.0]))


def test_parameter_file_fuses_the_twist_and_the_fix_position_only():
    """The shipped filter settings leave out the odometry's pose."""
    path = ROOT / 'ros/lidarslam/param/ekf_rko_lio.yaml'
    params = yaml.safe_load(path.read_text())['ekf_filter_node']['ros__parameters']
    assert params['twist0_config'] == [False] * 6 + [True] * 6 + [False] * 3
    assert params['pose0_config'] == [True] * 3 + [False] * 12
    assert 'odom0' not in params
    assert len(params['process_noise_covariance']) == 15
