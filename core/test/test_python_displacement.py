"""Surface displacement between two sessions (lidarslam.displacement, M3C2)."""

from __future__ import annotations

import numpy as np
import pytest

pytest.importorskip('scipy')
displacement = pytest.importorskip('lidarslam.displacement')


def _scene(rng, lift=0.0):
    """A 40 m x 40 m ground plane and a wall, sampled at random; a 6 m x 6 m patch of the ground
    raised by ``lift``."""
    ground = np.c_[rng.uniform(0, 40, 160000), rng.uniform(0, 40, 160000), np.zeros(160000)]
    wall = np.c_[rng.uniform(0, 40, 40000), np.full(40000, 40.0), rng.uniform(0, 5, 40000)]
    side = np.c_[np.full(40000, 0.0), rng.uniform(0, 40, 40000), rng.uniform(0, 5, 40000)]
    points = np.r_[ground, wall, side] + rng.normal(0, 0.01, (240000, 3))
    patch = (np.abs(points[:, 0] - 20) < 3) & (np.abs(points[:, 1] - 20) < 3) & (points[:, 2] < 0.5)
    points[patch, 2] += lift
    return points


def test_a_raised_patch_is_measured_and_the_rest_is_not() -> None:
    rng = np.random.default_rng(0)
    before, after = _scene(rng), _scene(rng, lift=0.3)
    result = displacement.displacement(before, after)
    inside = (np.abs(result['cores'][:, 0] - 20) < 2) & (np.abs(result['cores'][:, 1] - 20) < 2)
    assert np.median(result['distance'][inside]) == pytest.approx(0.3, abs=0.02)
    assert result['significant'][inside].mean() > 0.9
    assert result['significant'][~inside].mean() < 0.05
    summary = displacement.summarize(result)
    assert summary['fill_m3'] == pytest.approx(0.3 * 36, rel=0.3)
    assert summary['cut_m3'] > -1.0
    assert 'steep_squares' not in result, 'off unless asked for'


def test_a_shifted_session_is_realigned_per_tile() -> None:
    rng = np.random.default_rng(1)
    before, after = _scene(rng), _scene(rng) + [0.15, -0.1, 0.05]
    result = displacement.displacement(before, after)
    assert np.percentile(np.abs(result['distance']), 95) < 0.05
    assert result['significant'].mean() < 0.05


def _heap(rng, height, half=20.0, degrees=30.0, top=0.0):
    """Open ground, 40 m x 40 m, with a cone of ``height`` (a pit where negative), flat within
    ``top`` of its axis, whose sides are at ``degrees``."""
    points = np.c_[rng.uniform(-half, half, (200000, 2)), np.zeros(200000)]
    radius = np.linalg.norm(points[:, :2], axis=1)
    slope = np.tan(np.radians(degrees))
    points[:, 2] = np.sign(height) * np.clip(
        abs(height) - slope * np.maximum(radius - top, 0), 0, None)
    return points + rng.normal(0, 0.01, points.shape)


def test_the_volume_of_a_heap_that_grows_is_not_short_on_its_sides() -> None:
    rng = np.random.default_rng(2)
    result = displacement.displacement(_heap(rng, 2.5), _heap(rng, 3.2))
    # A cone's volume is pi / 3 * radius ** 2 * height, its radius the height over tan 30.
    true = np.pi / 3 * 3 * (3.2 ** 3 - 2.5 ** 3)
    fill = displacement.summarize(result)['fill_m3']
    assert fill == pytest.approx(true, rel=0.07)


def test_open_ground_is_not_realigned_sideways() -> None:
    # Nothing fixes a sideways movement here but the heap, whose sides moved because it grew.
    rng = np.random.default_rng(3)
    before, after = _heap(rng, 1.0) + [9.0, 9.0, 0.0], _heap(rng, 2.0) + [9.0, 9.0, 0.03]
    _, transforms = displacement.realign(before, after)
    for entry in transforms:
        moved = np.asarray(entry['transform'])
        centre = np.r_[(np.asarray(entry['tile']) + 0.5) * displacement.ICP_TILE_M, 0.0, 1.0]
        shift = (moved @ centre - centre)[:3]
        assert np.abs(shift[:2]).max() < 0.03, entry
        assert shift[2] == pytest.approx(-0.03, abs=0.02), entry


@pytest.mark.parametrize('sign', [1, -1])
def test_the_volume_on_sides_too_steep_for_a_core_is_counted(sign) -> None:
    rng = np.random.default_rng(4)
    degrees, top, heights = 60.0, 1.5, (1.0, 2.2)
    result = displacement.displacement(
        *(_heap(rng, sign * h, degrees=degrees, top=top) for h in heights), steep_sides=True)

    def volume(height):
        foot = top + height / np.tan(np.radians(degrees))
        return np.pi * height / 3 * (top ** 2 + top * foot + foot ** 2)
    true = sign * (volume(heights[1]) - volume(heights[0]))
    summary = displacement.summarize(result)
    kind = 'fill_m3' if sign > 0 else 'cut_m3'
    assert summary[kind] == pytest.approx(true, rel=0.05)
    result.pop('steep_squares')  # as without the option
    assert abs(displacement.summarize(result)[kind]) < 0.9 * abs(true)


def test_steep_things_that_did_not_change_add_no_volume() -> None:
    # A bank at 70 degrees beside ground that was raised, and one far from any change.
    def scene(rng, lift):
        points = np.c_[rng.uniform(0, 40, (240000, 2)), np.zeros(240000)]
        for x in (12.0, 30.0):
            points[:, 2] += np.clip((points[:, 0] - x) * np.tan(np.radians(70)), 0, 2.0)
        raised = (np.abs(points[:, 1] - 20) < 3) & (points[:, 0] > 8) & (points[:, 0] < 11.5)
        points[raised, 2] += lift
        return points + rng.normal(0, 0.01, points.shape)
    rng = np.random.default_rng(5)
    result = displacement.displacement(scene(rng, 0.0), scene(rng, 0.4), steep_sides=True)
    summary = displacement.summarize(result)
    assert len(result['steep_squares']), 'the bank beside the raised ground is looked at'
    assert summary['fill_m3'] == pytest.approx(0.4 * 6 * 3.5, abs=0.6)
    assert summary['cut_m3'] > -0.4
