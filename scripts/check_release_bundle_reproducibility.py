#!/usr/bin/env python3
"""Build and verify one reproducible pre-tag release-bundle candidate."""

from __future__ import annotations

import argparse
import hashlib
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
from typing import Any
import uuid

from build_release_bundle import build_release_bundle
from check_published_release import verify_release_bundle_payload


REPO_ROOT = Path(__file__).resolve().parents[1]


def rehearse_release_bundle(
    root: Path,
    output: Path | None,
    *,
    tag: str,
    git_commit: str,
) -> dict[str, Any]:
    """
    Build twice, verify both archives, and publish one checked candidate.

    Without an output path the archives are only checked and none is kept.
    """
    if output is not None:
        output = output.resolve()
        if output.exists():
            raise ValueError(
                f'refusing to overwrite release bundle: {output}'
            )

    version = (root / 'VERSION').read_text(encoding='utf-8').strip()
    with tempfile.TemporaryDirectory(
        prefix='lidarslam-release-bundle-',
    ) as temp_dir:
        temporary_root = Path(temp_dir)
        first = temporary_root / 'first.tar.gz'
        second = temporary_root / 'second.tar.gz'
        first_manifest = build_release_bundle(
            root,
            first,
            tag=tag,
            git_commit=git_commit,
        )
        second_manifest = build_release_bundle(
            root,
            second,
            tag=tag,
            git_commit=git_commit,
        )
        first_payload = first.read_bytes()
        second_payload = second.read_bytes()
        verify_release_bundle_payload(
            first_payload,
            version=version,
            tag=tag,
            commit=git_commit,
        )
        verify_release_bundle_payload(
            second_payload,
            version=version,
            tag=tag,
            commit=git_commit,
        )
        if first_manifest != second_manifest or first_payload != second_payload:
            raise ValueError(
                'repeated release-bundle builds are not byte-identical'
            )

        if output is not None:
            output.parent.mkdir(parents=True, exist_ok=True)
            temporary_output = output.with_name(
                f'.{output.name}.{uuid.uuid4().hex}.tmp'
            )
            try:
                shutil.copyfile(first, temporary_output)
                os.link(temporary_output, output)
            except FileExistsError as exc:
                raise ValueError(
                    f'refusing to overwrite release bundle: {output}'
                ) from exc
            finally:
                temporary_output.unlink(missing_ok=True)

    return {
        'status': 'PASS',
        'bundle': None if output is None else str(output),
        'sha256': hashlib.sha256(first_payload).hexdigest(),
        'size_bytes': len(first_payload),
        'files': len(first_manifest['files']),
        'tag': tag,
        'git_commit': git_commit,
    }


def _git_output(root: Path, *args: str) -> str:
    return subprocess.run(
        ['git', *args],
        cwd=root,
        check=True,
        capture_output=True,
        text=True,
    ).stdout.strip()


def is_past_release(
    root: Path,
    *,
    tag: str,
    git_commit: str,
    allow_released_version: bool,
) -> bool:
    """
    Tell whether the commit is development after the release of its version.

    Any other commit that differs from an existing tag is refused.
    """
    tagged = subprocess.run(
        ['git', 'rev-parse', '--verify', f'refs/tags/{tag}^{{commit}}'],
        cwd=root,
        check=False,
        capture_output=True,
        text=True,
    )
    tagged_commit = tagged.stdout.strip()
    if tagged.returncode != 0 or tagged_commit == git_commit:
        return False
    if not allow_released_version:
        raise ValueError(
            f'tag {tag} already names {tagged_commit}, not HEAD {git_commit}'
        )
    descends = subprocess.run(
        ['git', 'merge-base', '--is-ancestor', tagged_commit, git_commit],
        cwd=root,
        check=False,
        capture_output=True,
        text=True,
    )
    if descends.returncode != 0:
        raise ValueError(
            f'tag {tag} names {tagged_commit}, which HEAD {git_commit} '
            'does not descend from'
        )
    return True


def parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        'output',
        type=Path,
        help='Path for the verified candidate .tar.gz (must not exist)',
    )
    parser.add_argument(
        '--allow-released-version',
        action='store_true',
        help=(
            'If the tag of VERSION exists and HEAD descends from it, check '
            'the bundle but keep none (for CI between two releases)'
        ),
    )
    return parser.parse_args(argv)


def main(argv: list[str] | None = None) -> int:
    args = parse_args(argv)
    try:
        if _git_output(REPO_ROOT, 'status', '--porcelain'):
            raise ValueError(
                'release-bundle rehearsal requires a clean source worktree'
            )
        version = (REPO_ROOT / 'VERSION').read_text(
            encoding='utf-8'
        ).strip()
        tag = f'v{version}'
        git_commit = _git_output(REPO_ROOT, 'rev-parse', 'HEAD')
        past_release = is_past_release(
            REPO_ROOT,
            tag=tag,
            git_commit=git_commit,
            allow_released_version=args.allow_released_version,
        )
        report = rehearse_release_bundle(
            REPO_ROOT,
            None if past_release else args.output,
            tag=tag,
            git_commit=git_commit,
        )
    except (OSError, subprocess.CalledProcessError, ValueError) as exc:
        print(f'release-bundle rehearsal error: {exc}', file=sys.stderr)
        return 2
    print(json.dumps(report, indent=2, sort_keys=True))
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
