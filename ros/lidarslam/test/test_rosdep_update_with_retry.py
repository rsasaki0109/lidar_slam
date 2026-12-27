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

"""Tests for the rosdep retry helper of CI and the Docker build."""

from __future__ import annotations

import os
from pathlib import Path
import subprocess

import pytest


REPO_ROOT = Path(__file__).resolve().parents[3]
SCRIPT = REPO_ROOT / 'scripts' / 'rosdep_update_with_retry.sh'

# Fails while its counter file is below FAIL_INIT or FAIL_UPDATE; init writes the sources list.
FAKE_ROSDEP = """#!/usr/bin/env bash
echo "rosdep $*" >>"$CALL_LOG"
count=$(( $(cat "$COUNTS/$1" 2>/dev/null || echo 0) + 1 ))
echo "$count" >"$COUNTS/$1"
if [[ "$1" == init ]]; then
  ((count > FAIL_INIT)) || exit 1
  touch "$ROSDEP_SOURCES_LIST"
else
  ((count > FAIL_UPDATE)) || exit 1
fi
"""


def _run(tmp_path, *, fail_init=0, fail_update=0, initialized=False):
    fake_bin = tmp_path / 'bin'
    fake_bin.mkdir()
    log = tmp_path / 'calls.log'
    sources = tmp_path / '20-default.list'
    if initialized:
        sources.touch()
    (fake_bin / 'rosdep').write_text(FAKE_ROSDEP, encoding='utf-8')
    (fake_bin / 'sleep').write_text(
        '#!/usr/bin/env bash\necho "sleep $*" >>"$CALL_LOG"\n', encoding='utf-8')
    for command in fake_bin.iterdir():
        command.chmod(0o755)
    env = {key: value for key, value in os.environ.items() if not key.startswith('ROSDEP_')}
    env.update(
        PATH=f"{fake_bin}:{os.environ['PATH']}", CALL_LOG=str(log), COUNTS=str(tmp_path),
        ROSDEP_SOURCES_LIST=str(sources), FAIL_INIT=str(fail_init),
        FAIL_UPDATE=str(fail_update))
    result = subprocess.run(
        ['bash', str(SCRIPT), 'jazzy'], check=False, capture_output=True, text=True, env=env)
    return result, log.read_text(encoding='utf-8').splitlines()


@pytest.mark.parametrize('initialized', [False, True])
def test_success_at_once_does_not_wait(tmp_path, initialized):
    """The sources list is made only when it is missing."""
    result, calls = _run(tmp_path, initialized=initialized)
    assert result.returncode == 0, result.stderr
    assert calls == ([] if initialized else ['rosdep init']) + [
        'rosdep update --rosdistro jazzy']


def test_failed_init_and_update_are_tried_again(tmp_path):
    """Both steps are retried, and a finished init is not repeated."""
    result, calls = _run(tmp_path, fail_init=1, fail_update=2)
    assert result.returncode == 0, result.stderr
    update = 'rosdep update --rosdistro jazzy'
    assert calls == [
        'rosdep init', 'sleep 15', 'rosdep init', update, 'sleep 30', update, 'sleep 60', update]


def test_lasting_failure_is_reported(tmp_path):
    """The helper gives up after five attempts with an error."""
    result, calls = _run(tmp_path, fail_update=99, initialized=True)
    assert result.returncode == 1
    assert [call for call in calls if call.startswith('sleep')] == [
        'sleep 15', 'sleep 30', 'sleep 60', 'sleep 120']
    assert sum(call.startswith('rosdep update') for call in calls) == 5
    assert 'rosdep update failed after 5 attempts' in result.stderr
