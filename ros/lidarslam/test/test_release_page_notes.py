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
#    in the documentation and/or other materials provided with the
#    distribution.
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

"""Links of the notes on the GitHub Release page."""

from __future__ import annotations

import importlib.util
from pathlib import Path
import re

import pytest

ROOT = Path(__file__).resolve().parents[3]
SPEC = importlib.util.spec_from_file_location(
    'release_page_notes', ROOT / 'scripts' / 'release_page_notes.py')
assert SPEC is not None and SPEC.loader is not None
NOTES = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(NOTES)

BASE = 'https://github.com/owner/name'


def _convert(text: str) -> str:
    return NOTES.release_page_notes(
        text, source='docs/releases/v1.2.3.md', repository='owner/name', tag='v1.2.3')


@pytest.mark.parametrize(('link', 'expected'), [
    ('[a](../setup-check.md)', f'[a]({BASE}/blob/v1.2.3/docs/setup-check.md)'),
    ('[a](v1.2.2.md#changes)', f'[a]({BASE}/blob/v1.2.3/docs/releases/v1.2.2.md#changes)'),
    ('[a](#checks)', f'[a]({BASE}/blob/v1.2.3/docs/releases/v1.2.3.md#checks)'),
    ('[a](../../CHANGELOG.md "log")', f'[a]({BASE}/blob/v1.2.3/CHANGELOG.md "log")'),
    ('![a](../assets/a.png)', f'![a]({BASE}/raw/v1.2.3/docs/assets/a.png)'),
    ('[a](https://example.org/b.md)', '[a](https://example.org/b.md)'),
])
def test_links_point_to_the_tagged_files(link: str, expected: str) -> None:
    assert _convert(f'See {link}, then\n') == f'See {expected}, then\n'


def test_code_blocks_stay_as_they_are() -> None:
    text = '```bash\necho "[a](../b.md)"\n```\n'
    assert _convert(text) == text


def test_links_must_stay_in_the_repository() -> None:
    with pytest.raises(ValueError, match='leaves the repository'):
        _convert('[a](../../../b.md)')


def test_current_notes_link_to_files_that_exist() -> None:
    version = (ROOT / 'VERSION').read_text(encoding='utf-8').strip()
    source = f'docs/releases/v{version}.md'
    text = NOTES.release_page_notes(
        (ROOT / source).read_text(encoding='utf-8'),
        source=source, repository='owner/name', tag=f'v{version}')
    paths = re.findall(rf'\]\({BASE}/(?:blob|raw)/v{re.escape(version)}/([^)#\s]+)', text)
    assert paths
    assert [path for path in paths if not (ROOT / path).exists()] == []


def test_release_workflow_publishes_the_converted_notes() -> None:
    workflow = (ROOT / '.github' / 'workflows' / 'release.yml').read_text(encoding='utf-8')
    assert 'scripts/release_page_notes.py' in workflow
    assert 'body_path: release-page-notes.md' in workflow
