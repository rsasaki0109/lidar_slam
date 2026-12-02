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
        _pending=None, gate_growth=0.0, _last_accepted=None)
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


def test_the_tracking_gate_widens_with_distance_up_to_its_cap() -> None:
    assert relocalization.tracking_gate(0.0, 0.02) == pytest.approx(0.20)
    assert relocalization.tracking_gate(40.0, 0.02) == pytest.approx(1.00)
    cap = relocalization.TRACK_GATE_MAX_M
    assert relocalization.tracking_gate(1e4, 0.02) == pytest.approx(cap)
    assert relocalization.tracking_gate(1e4, 0.0) == pytest.approx(0.20)


class ReferenceMatcher:
    """match_with_reference proposes the prior moved ``offset`` metres sideways."""

    def __init__(self, offset):
        self.offset = offset

    def match_with_reference(self, points, prior):
        proposal = prior.copy()
        proposal[1, 3] += self.offset
        return 3, proposal


def tracker(growth: float, confirm: bool = False) -> StartupRelocalization:
    track = StartupRelocalization.__new__(StartupRelocalization)
    track.__dict__.update(
        prior=None, anywhere=True, expired=False, transform=np.eye(4), track=True,
        matcher=ReferenceMatcher(0.5), gate_growth=growth, _last_accepted=np.zeros(3),
        confirm_far=confirm, _far=None)
    return track


@pytest.mark.parametrize('growth, travelled, accepted', [
    (0.0, 30.0, False),   # the fixed 0.20 m gate refuses a 0.5 m correction
    (0.02, 5.0, False),   # 0.30 m after 5 m
    (0.02, 30.0, True),   # 0.80 m after 30 m
])
def test_a_tracking_match_far_from_the_prediction_needs_distance_travelled(
        growth: float, travelled: float, accepted: bool) -> None:
    odometry = np.eye(4)
    odometry[0, 3] = travelled
    result = tracker(growth)._match(odometry, odometry, odometry, np.zeros((10, 3)))
    assert (result is not None) == accepted


def test_a_negative_gate_growth_is_refused() -> None:
    with pytest.raises(ValueError):
        StartupRelocalization([('unused', np.eye(4))], None, gate_growth=-0.1)


def test_a_far_correction_is_taken_only_when_the_next_match_agrees() -> None:
    track = tracker(0.0, confirm=True)
    odometry = np.eye(4)
    points = np.zeros((10, 3))
    assert track._match(odometry, odometry, odometry, points) is None  # held
    track.matcher.offset = 1.5  # a different correction replaces it
    assert track._match(odometry, odometry, odometry, points) is None
    track.matcher.offset = 1.4  # agrees with 1.5 within 0.20 m
    assert track._match(odometry, odometry, odometry, points) is not None
    assert track._far is None


def test_a_correction_beyond_two_metres_is_refused_even_when_repeated() -> None:
    track = tracker(0.0, confirm=True)
    track.matcher.offset = 2.5
    odometry = np.eye(4)
    for _ in range(3):
        assert track._match(odometry, odometry, odometry, np.zeros((10, 3))) is None
