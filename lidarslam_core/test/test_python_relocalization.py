"""Search pacing of ``live --relocalize-anywhere`` (StartupRelocalization), with a fake matcher.

With ``background`` a search runs on a worker thread: keyframes keep arriving while it runs, and
its result is used at the first keyframe after it finishes.

A search that registers candidates and finds nothing doubles the wait before the next search, in
data time, up to ANYWHERE_MAX_INTERVAL_SEC; a search with no candidate under the Scan Context gate
leaves the wait as it is, and a found candidate resets it.
"""

from __future__ import annotations

import threading
from concurrent.futures import ThreadPoolExecutor

import numpy as np
import pytest

pytest.importorskip('lidarslam._core')
from lidarslam import relocalization  # noqa: E402
from lidarslam.relocalization import StartupRelocalization  # noqa: E402


class FakeMatcher:
    """match_anywhere returns ``found`` (or None); rank_anywhere reports ``best`` as the
    closest Scan Context distance."""

    def __init__(self):
        self.searches: list[float] = []
        self.best = 0.1
        self.found = None
        self.stamp = 0.0

    def match_anywhere(self, points):
        self.searches.append(self.stamp)
        return self.found

    def rank_anywhere(self, points, count):
        return [(self.best, 0, 0)]


def searcher() -> tuple[StartupRelocalization, FakeMatcher]:
    search = StartupRelocalization.__new__(StartupRelocalization)
    matcher = FakeMatcher()
    search.__dict__.update(
        prior=None, anywhere=True, _candidate=None, _last_search=-np.inf,
        _search_interval=relocalization.ANYWHERE_INTERVAL_SEC, matcher=matcher,
        _surfaces=None, first_stamp=0.0, expired=False, transform=None, anchor_stamp=None,
        track=False, _odometry=[], _observations=[], _initial_odometry=None, _executor=None,
        _pending=None)
    return search, matcher


def feed(search: StartupRelocalization, matcher: FakeMatcher, start: float, end: float) -> None:
    eye = np.eye(4)
    for stamp in np.arange(start, end, 0.5):
        matcher.stamp = float(stamp)
        search.observe(float(stamp), 0, eye, eye, eye, None, np.zeros((10, 3), np.float32))


def test_failed_registrations_back_off_to_the_maximum() -> None:
    search, matcher = searcher()
    feed(search, matcher, 0.0, 200.0)
    gaps = np.diff(matcher.searches)
    assert list(gaps[:2]) == [4.0, 8.0]
    assert set(gaps[2:]) == {relocalization.ANYWHERE_MAX_INTERVAL_SEC}


def test_searches_without_a_candidate_keep_the_interval() -> None:
    search, matcher = searcher()
    matcher.best = relocalization.ANYWHERE_DESCRIPTOR_GATE + 0.01
    feed(search, matcher, 0.0, 20.0)
    assert set(np.diff(matcher.searches)) == {relocalization.ANYWHERE_INTERVAL_SEC}


def test_a_found_candidate_resets_the_interval() -> None:
    search, matcher = searcher()
    feed(search, matcher, 0.0, 40.0)
    assert search._search_interval == relocalization.ANYWHERE_MAX_INTERVAL_SEC
    matcher.found = (0, np.eye(4))
    feed(search, matcher, 40.0, 100.0)
    # The first candidate is kept and resets the wait; the next search confirms it and anchors.
    assert search.transform is not None
    assert matcher.searches[-1] - matcher.searches[-2] == relocalization.ANYWHERE_INTERVAL_SEC


class BlockingMatcher(FakeMatcher):
    """match_anywhere waits until ``release`` is set."""

    def __init__(self):
        super().__init__()
        self.release = threading.Event()

    def match_anywhere(self, points):
        self.release.wait(10)
        return super().match_anywhere(points)


def test_a_background_search_does_not_stall_keyframes() -> None:
    search, _ = searcher()
    matcher = BlockingMatcher()
    matcher.found = (0, np.eye(4))
    search.matcher = matcher
    search._executor = ThreadPoolExecutor(max_workers=1)
    try:
        feed(search, matcher, 0.0, 10.0)  # returns while the first search is still blocked
        assert search._pending is not None and not search._pending[0].done()
        assert search.transform is None
        matcher.release.set()
        search._pending[0].result(timeout=10)
        feed(search, matcher, 10.0, 11.0)  # the finished search gives the first candidate
        assert search._candidate is not None and search.transform is None
        t = 11.0
        while search.transform is None and t < 100.0:
            if search._pending is not None:
                search._pending[0].result(timeout=10)
            feed(search, matcher, t, t + 0.5)
            t += 0.5
        assert search.transform is not None
        assert search.anchor_stamp >= 11.0
    finally:
        search.close()
    assert search._executor is None


class OffsetMatcher:
    """match_with_reference proposes the prior moved ``offset`` metres sideways."""

    def __init__(self, offset):
        self.offset = offset

    def match_with_reference(self, points, prior):
        proposal = prior.copy()
        proposal[1, 3] += self.offset
        return 3, proposal


def overlap_tracker(gate, wall_y: float) -> StartupRelocalization:
    """A tracker whose one stored window is a wall of points at ``y = wall_y``."""
    xs, zs = np.meshgrid(np.arange(-5, 5, 0.1), np.arange(0, 3, 0.1))
    wall = np.stack([xs.ravel(), np.full(xs.size, wall_y), zs.ravel()], 1).astype(np.float32)
    track = StartupRelocalization.__new__(StartupRelocalization)
    track.__dict__.update(
        prior=None, anywhere=True, expired=False, transform=np.eye(4), track=True,
        matcher=OffsetMatcher(0.5), overlap_gate=gate, _window_keys=[(0, 0)],
        _window_poses=np.eye(4)[None], _read_window=lambda session, submap: wall)
    return track


# The query is a wall at y = 0 in its own frame; the registration moves it 0.5 m sideways.
QUERY = overlap_tracker(None, 0.0)._read_window(0, 0)


@pytest.mark.parametrize('gate, wall_y, accepted', [
    (None, 0.5, False),  # without the gate a 0.5 m correction is refused
    (0.9, 0.5, True),    # the moved window lies on the stored wall
    (0.9, 0.0, False),   # the moved window misses it
])
def test_the_overlap_gate_accepts_a_far_match_that_lies_on_the_store(
        gate, wall_y: float, accepted: bool) -> None:
    eye = np.eye(4)
    result = overlap_tracker(gate, wall_y)._match(eye, eye, eye, QUERY)
    assert (result is not None) == accepted


def test_an_overlap_gate_outside_zero_to_one_is_refused() -> None:
    with pytest.raises(ValueError):
        StartupRelocalization([('unused', np.eye(4))], None, overlap_gate=1.5)
