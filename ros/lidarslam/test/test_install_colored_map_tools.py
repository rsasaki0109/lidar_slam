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
#  * Redistributions in binary form must reproduce the above copyright
#    notice, this list of conditions and the following disclaimer in the
#    documentation and/or other materials provided with the distribution.
#
# THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
# "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
# LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR
# A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT
# HOLDER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL,
# SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT
# LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE,
# DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY
# THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
# (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
# OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.

"""The installed colored-map helpers are the moved modules, not their shims."""

from __future__ import annotations

import os
from pathlib import Path
import shutil
import subprocess

import pytest

PACKAGE_ROOT = Path(__file__).resolve().parents[1]
REPO_ROOT = PACKAGE_ROOT.parents[1]
MODULE = PACKAGE_ROOT / 'cmake' / 'install_colored_map_tools.cmake'


@pytest.mark.skipif(shutil.which('cmake') is None, reason='needs cmake')
@pytest.mark.parametrize('shim_age', [-10, 0, 10])
def test_moved_modules_are_installed_whatever_the_file_times(tmp_path, shim_age):
    """A checkout can write the shims in another second than the modules."""
    tools = tmp_path / 'tools'
    for name, age in (('colored_map', 0), ('gaussian_splatting', shim_age)):
        shutil.copytree(REPO_ROOT / 'tools' / name, tools / name)
        for path in (tools / name).rglob('*.py'):
            os.utime(path, (1_700_000_000 + age,) * 2)
    source = tmp_path / 'source'
    source.mkdir()
    (source / 'CMakeLists.txt').write_text(
        'cmake_minimum_required(VERSION 3.16)\n'
        'project(install_colored_map_tools NONE)\n'
        f'include("{MODULE}")\n'
        f'lidarslam_install_colored_map_tools("{tools}" out)\n',
        encoding='utf-8')
    build, prefix = tmp_path / 'build', tmp_path / 'prefix'
    subprocess.run(
        ['cmake', '-S', str(source), '-B', str(build), f'-DCMAKE_INSTALL_PREFIX={prefix}'],
        check=True, capture_output=True)
    subprocess.run(['cmake', '--install', str(build)], check=True, capture_output=True)

    moved = {path.name for path in (tools / 'colored_map').glob('*.py')}
    own = {path.name for path in (tools / 'gaussian_splatting').glob('*.py')}
    assert 'posed_images.py' in moved & own
    assert 'train_gsplat.py' in own - moved
    assert {path.name for path in (prefix / 'out').glob('*.py')} == moved | own
    for name in moved | own:
        directory = 'colored_map' if name in moved else 'gaussian_splatting'
        assert (prefix / 'out' / name).read_bytes() == (tools / directory / name).read_bytes(), name


def test_package_uses_this_install_rule():
    cmake = (PACKAGE_ROOT / 'CMakeLists.txt').read_text(encoding='utf-8')
    assert 'include(cmake/install_colored_map_tools.cmake)' in cmake
    assert '../../tools/gaussian_splatting' not in cmake
