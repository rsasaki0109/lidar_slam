"""The occupancy grid of a store (lidarslam.nav_grid)."""

from pathlib import Path

import numpy as np
import pytest

pytest.importorskip('lidarslam')
pytest.importorskip('scipy')

from lidarslam import nav_grid  # noqa: E402


def _ramp_corridor() -> tuple[np.ndarray, np.ndarray]:
    """A corridor climbing 0.1 m per metre: floor 0.5 m under the path, a wall, a ceiling."""
    x = np.arange(0.0, 10.0, 0.05)
    path = np.stack([x[::20], np.zeros(10), 0.1 * x[::20]], axis=1)

    def sheet(y, dz):
        gx, gy = np.meshgrid(x, y)
        return np.stack([gx.ravel(), gy.ravel(), 0.1 * gx.ravel() + dz], axis=1)

    floor = sheet(np.arange(-1.45, 1.45, 0.05), -0.5)
    wall = np.concatenate([sheet(np.array([1.52, 1.56]), dz) for dz in (-0.2, 0.2, 0.6)])
    ceiling = sheet(np.arange(-1.45, 1.45, 0.1), 2.0)
    return np.concatenate([floor, wall, ceiling]), path


def _at(grid, origin, x, y, resolution=0.1):
    return grid[int((y - origin[1]) // resolution), int((x - origin[0]) // resolution)]


def test_heights_follow_the_path_up_a_ramp() -> None:
    points, path = _ramp_corridor()
    grid, origin = nav_grid.build(points, [path])
    for x in (0.55, 4.55, 8.55):
        assert _at(grid, origin, x, 0.65) == nav_grid.FREE  # floor, under a ceiling
        assert _at(grid, origin, x, 1.55) == nav_grid.OCCUPIED


def test_driven_cells_are_free_unless_something_stands_there() -> None:
    path = np.array([[0.05, 0.05, 0.0], [5.05, 0.05, 0.0]])
    box = np.array([[3.05, 0.05, 0.1], [3.05, 0.05, 0.3], [9.0, 9.0, 0.1]])
    grid, origin = nav_grid.build(box, [path], max_range=2.0)
    assert _at(grid, origin, 2.05, 0.05) == nav_grid.FREE
    assert _at(grid, origin, 3.05, 0.05) == nav_grid.OCCUPIED
    assert grid.shape[0] < 20  # the point beyond max_range does not grow the grid
    single, origin = nav_grid.build(box[:1], [path])  # one point is not an obstacle
    assert _at(single, origin, 3.05, 0.05) == nav_grid.FREE


def test_grid_files_read_back(tmp_path: Path) -> None:
    points, path = _ramp_corridor()
    grid, origin = nav_grid.build(points, [path])
    again, corner, resolution = nav_grid.read(nav_grid.write(grid, origin, 0.1, tmp_path))
    assert np.array_equal(again, grid)
    assert corner == pytest.approx(origin) and resolution == 0.1
    with pytest.raises(ValueError):
        nav_grid.build(points, [])


def test_small_gaps_in_the_floor_are_filled_but_not_wide_ones() -> None:
    y = np.arange(0.05, 3.0, 0.1)
    rings = np.concatenate([np.stack([np.full(len(y), x), y, np.full(len(y), -0.5)], axis=1)
                            for x in (1.05, 1.55, 4.05)])
    path = np.array([[-1.0, 1.0, 0.0]])
    filled, origin = nav_grid.build(rings, [path])
    assert _at(filled, origin, 1.35, 1.55) == nav_grid.FREE
    assert _at(filled, origin, 2.85, 1.55) == nav_grid.UNKNOWN
    raw, origin = nav_grid.build(rings, [path], gap=0.0)
    assert _at(raw, origin, 1.35, 1.55) == nav_grid.UNKNOWN


def test_points_in_pieces_give_the_same_grid() -> None:
    points, path = _ramp_corridor()
    points = np.random.default_rng(1).permutation(points)
    grid, origin = nav_grid.build(points, [path])
    builder = nav_grid.GridBuilder([path])
    for piece in np.array_split(points, 7):
        builder.add(piece)
    again, corner = builder.grid()
    assert np.array_equal(again, grid) and corner == origin
