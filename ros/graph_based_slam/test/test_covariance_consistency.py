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


"""Tests for scripts/evaluate_covariance_consistency.py on synthetic odometry."""

import importlib.util
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[3]
SPEC = importlib.util.spec_from_file_location(
    'covariance_consistency', ROOT / 'scripts/evaluate_covariance_consistency.py')
MODULE = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(MODULE)


def _synthetic(scale_t, scale_r, seconds=600.0, seed=3):
    """Make a 10 Hz odometry whose per-scan errors are drawn from scale * covariance."""
    rng = np.random.default_rng(seed)
    n = int(seconds * 10)
    t = np.arange(n) * 0.1
    yaw = 0.3 * np.sin(t / 40.0)
    speed = 6.0 + 2.0 * np.sin(t / 25.0)
    step = np.stack([np.cos(yaw), np.sin(yaw), np.zeros(n)], 1) * (speed * 0.1)[:, None]
    gt_p = np.cumsum(step, 0)
    cov = np.zeros((n, 6, 6))
    for i in range(n):
        a = rng.normal(size=(6, 6))
        cov[i] = a @ a.T + np.eye(6) * (1.0 + 4.0 * (i // 600 % 2))
    noise_t = np.array([rng.multivariate_normal(np.zeros(3), scale_t * c[:3, :3]) for c in cov])
    noise_r = rng.normal(size=n) * np.sqrt(scale_r * cov[:, 5, 5])
    odom_p = np.cumsum(step + noise_t, 0)
    odom_yaw = yaw + np.cumsum(noise_r)
    quat = np.stack([np.zeros(n), np.zeros(n), np.sin(odom_yaw / 2), np.cos(odom_yaw / 2)], 1)
    gt_q = np.stack([np.zeros(n), np.zeros(n), np.sin(yaw / 2), np.cos(yaw / 2)], 1)
    sel = np.arange(0, n, 10)
    return (t, odom_p, quat, cov), (t[sel], gt_p[sel], gt_q[sel])


def test_recovers_the_scale_of_independent_errors():
    """Independent per-scan errors give the same scale at every horizon."""
    odom, gt = _synthetic(4e-4, 1e-5)
    report = MODULE.evaluate(odom, gt, [1.0, 2.0, 5.0], 1.0)
    for row in report['along_track']['horizons']:
        assert 2.5e-4 < row['scale'] < 6e-4, row
    assert 0.35 < report['along_track']['growth_exponent'] < 0.65
    for row in report['yaw']['horizons']:
        assert 0.6e-5 < row['scale'] < 1.6e-5, row
    for third in report['along_track']['terciles']:
        assert 0.6 < third['nees'] < 1.6, third


def test_identity_or_zero_orientation_means_none(tmp_path):
    """A ground truth without orientations skips the yaw check."""
    for quat in ('0 0 0 1', '0 0 0 0'):
        path = tmp_path / 'gt.txt'
        path.write_text(f'0.0 0 0 0 {quat}\n1.0 1 0 0 {quat}\n', encoding='utf-8')
        assert MODULE.load_tum(path)[2] is None
    odom, gt = _synthetic(4e-4, 1e-5, seconds=60.0)
    report = MODULE.evaluate(odom, (gt[0], gt[1], None), [1.0], 1.0)
    assert 'yaw' not in report


def test_window_pairs_skip_gaps():
    """Pairs across a gap in the ground truth are left out."""
    pairs = MODULE.window_pairs(np.array([0.0, 1.0, 2.0, 5.0, 6.0]), 1.0)
    assert pairs == [(0, 1), (1, 2), (3, 4)]


def test_markdown_lists_every_horizon():
    """The Markdown report has a row per horizon and the yaw table."""
    odom, gt = _synthetic(4e-4, 1e-5, seconds=120.0)
    text = MODULE.markdown(MODULE.evaluate(odom, gt, [1.0, 2.0], 1.0))
    assert '| 1 |' in text and '| 2 |' in text and 'Yaw change' in text
