#!/usr/bin/env python3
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

"""
Write a release's notes for its GitHub Release page.

The notes in docs/releases/ link to other pages relatively. The release page does not live in the
repository tree, so there those links lead nowhere. This makes them point to the tagged files.
"""

from __future__ import annotations

import argparse
from pathlib import Path
import posixpath
import re

REPO_ROOT = Path(__file__).resolve().parents[1]
FENCE = re.compile(r'^\s*(```|~~~)')
LINK = re.compile(r'(\]\()([^)\s]+)((?:\s+"[^"]*")?\))')
ABSOLUTE = re.compile(r'^(?:[a-z][a-z0-9+.-]*:|//)', re.IGNORECASE)


def release_page_notes(text: str, *, source: str, repository: str, tag: str) -> str:
    """Return the Markdown with relative links made absolute at the tag."""
    base = f'https://github.com/{repository}'

    def absolute(match: re.Match[str]) -> str:
        target = match.group(2)
        if ABSOLUTE.match(target):
            return match.group(0)
        path, separator, anchor = target.partition('#')
        path = posixpath.normpath(posixpath.join(posixpath.dirname(source), path)) if path \
            else source
        if path.startswith('../') or path.startswith('/'):
            raise ValueError(f'link leaves the repository: {target}')
        # raw/ serves a picture itself, blob/ the page around it.
        picture = text_before(match).endswith('!')
        view = 'raw' if picture else 'blob'
        return f'{match.group(1)}{base}/{view}/{tag}/{path}{separator}{anchor}{match.group(3)}'

    def text_before(match: re.Match[str]) -> str:
        before = match.string[:match.start()]
        opening = before.rfind('[')
        return before[:opening] if opening >= 0 else ''

    lines = []
    fenced = False
    for line in text.splitlines(keepends=True):
        if FENCE.match(line):
            fenced = not fenced
        lines.append(line if fenced else LINK.sub(absolute, line))
    return ''.join(lines)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.strip().splitlines()[0])
    parser.add_argument('notes', help='path in the repository, e.g. docs/releases/v0.14.0.md')
    parser.add_argument('--repository', required=True, help='OWNER/NAME')
    parser.add_argument('--tag', required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    text = (REPO_ROOT / args.notes).read_text(encoding='utf-8')
    args.output.write_text(
        release_page_notes(text, source=args.notes, repository=args.repository, tag=args.tag),
        encoding='utf-8')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
