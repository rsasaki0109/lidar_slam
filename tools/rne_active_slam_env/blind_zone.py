"""The axial blind zone, from the robot's own exploration grid, and what the harness does with it.

docs/roadmap/active-slam-2026-11.md, "Closing a loop around a blind crossing". A place is in
the blind zone when, along the corridor axis, the grid has no occupied cell within the LiDAR's
range in either direction. There the LiDAR does not hold the axis and the odometry can slip.

- ``BlindEdgeWeighting``: the backend down-weights adjacent edges along the axis inside the
  zone. It rewrites the odometry covariance the backend receives, then lets
  ``use_degeneracy_covariance_weighting`` scale the edge. Inside the zone the axis is the only
  weak direction. Outside, the covariance is isotropic, which the backend reads as "no
  diagnostics" and leaves unchanged.
- ``BlindLoopPolicy``: after a crossing, drive back to the entry side by a route that avoids the
  crossed stretch, so that a loop brackets the crossing.

Only the grid's x and y axes are tested as corridor axes. That is enough for the evaluation
worlds, whose corridors are axis-aligned in the odometry frame.
"""

from __future__ import annotations

import math
from typing import Any, Callable

import numpy as np
from scipy import ndimage
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import dijkstra

UNKNOWN, FREE, OCCUPIED = 0, 1, 2


def grid_array(grid: dict[str, Any]) -> tuple[np.ndarray, float, int, int]:
    """Return (cells[y, x], resolution, x0, y0) of the explorer's grid."""
    cells = np.frombuffer(bytes(grid['cells']), dtype=np.uint8).reshape(
        grid['height'], grid['width'])
    return cells, float(grid['resolution']), int(grid['x0']), int(grid['y0'])


def blind_state(grid: dict[str, Any], x: float, y: float, range_m: float = 70.0
                ) -> tuple[bool, float]:
    """Return (in the blind zone, corridor axis angle in the grid frame) at (x, y)."""
    if grid['width'] == 0:
        return False, 0.0
    cells, res, x0, y0 = grid_array(grid)
    h, w = cells.shape
    cx, cy = int(math.floor(x / res)) - x0, int(math.floor(y / res)) - y0
    if not (0 <= cx < w and 0 <= cy < h):
        return False, 0.0

    def ray(line: np.ndarray) -> tuple[float, float]:
        # (free extent, distance to the first occupied cell; inf when unknown or the grid's
        # edge comes first: no surface seen that way)
        blocked = np.nonzero(line != FREE)[0]
        if len(blocked) == 0:
            return len(line) * res, math.inf
        first = blocked[0]
        return first * res, (first * res if line[first] == OCCUPIED else math.inf)

    rays = {'+x': ray(cells[cy, cx + 1:]), '-x': ray(cells[cy, :cx][::-1]),
            '+y': ray(cells[cy + 1:, cx]), '-y': ray(cells[:cy, cx][::-1])}
    along_x = rays['+x'][0] + rays['-x'][0] >= rays['+y'][0] + rays['-y'][0]
    a, b = ('+x', '-x') if along_x else ('+y', '-y')
    return min(rays[a][1], rays[b][1]) > range_m, (0.0 if along_x else math.pi / 2)


class BlindEdgeWeighting:
    """Rewrite the odometry covariance so the backend down-weights axial edges in the zone."""

    def __init__(self) -> None:
        self.blind = False
        self.axis = 0.0  # odometry frame
        self.blind_messages = 0

    def wrap(self, original: Callable[..., Any]) -> Callable[..., Any]:
        def odometry_message(output: dict[str, Any], *args: Any) -> Any:
            msg = original(output, *args)
            if self.blind:
                q = output['pose'][3:7]
                yaw = math.atan2(2 * (q[3] * q[2] + q[0] * q[1]), 1 - 2 * (q[1] ** 2 + q[2] ** 2))
                phi = self.axis - yaw  # axis in the base frame
                c, s = math.cos(phi), math.sin(phi)
                rot = np.array([[c, -s], [s, c]])
                trans = rot @ np.diag([1e2, 1e-4]) @ rot.T
                cov = np.diag([0, 0, 1e-4, 1e-6, 1e-6, 1e-6]).astype(float)
                cov[:2, :2] = trans
                self.blind_messages += 1
            else:
                cov = np.eye(6) * 1e-4  # isotropic: read as no diagnostics, edge unchanged
            msg.pose_covariance = [float(v) for v in cov.ravel()]
            return msg
        return odometry_message


class BlindLoopPolicy:
    """After a blind crossing, return to its entry side by a route avoiding the crossed stretch."""

    def __init__(self, inflation_m: float, min_crossing_m: float = 10.0,
                 max_route_m: float = 400.0, anchor_back_m: float = 5.0,
                 reach_m: float = 3.0, stretch_clearance_m: float = 3.0):
        self.inflation = inflation_m
        self.min_crossing = min_crossing_m
        self.max_route = max_route_m
        self.anchor_back = anchor_back_m
        self.reach = reach_m
        self.clearance = stretch_clearance_m
        self.track: list[tuple[float, float]] = []  # estimated positions, one per update
        self.dist: list[float] = []
        self.entry: int | None = None
        self.pending: list[dict[str, Any]] = []  # crossings waiting for a loop
        self.active: dict[str, Any] | None = None
        self.log: list[dict[str, Any]] = []
        self.closed: list[list[tuple[float, float]]] = []  # stretches a loop went around

    def update(self, est: tuple[float, float], blind: bool, t: float) -> None:
        """Record the estimated position and close a crossing when the zone is left."""
        if self.track:
            self.dist.append(self.dist[-1] + math.hypot(est[0] - self.track[-1][0],
                                                        est[1] - self.track[-1][1]))
        else:
            self.dist.append(0.0)
        self.track.append(est)
        i = len(self.track) - 1
        if blind and self.entry is None:
            self.entry = i
        elif not blind and self.entry is not None:
            if self.dist[i] - self.dist[self.entry] >= self.min_crossing and \
                    self.active is not None:
                # Crossed while driving a loop route: that route is the loop.
                self.log.append({'event': 'crossing_on_loop', 't': t})
            elif self.dist[i] - self.dist[self.entry] >= self.min_crossing:
                back = self.dist[self.entry] - self.anchor_back
                j = max(k for k in range(self.entry + 1) if self.dist[k] <= max(back, 0.0))
                # Forbid only the stretch's middle: its ends meet the anchor and the exit.
                lo, hi = self.dist[self.entry] + 5.0, self.dist[i] - 5.0
                crossing = {'t': t, 'anchor': self.track[j], 'attempts': 0,
                            'stretch': [self.track[k] for k in range(self.entry, i + 1, 5)
                                        if lo <= self.dist[k] <= hi]}
                if self._known(crossing['stretch']):
                    self.log.append({'event': 'crossing_known', 't': t})
                    self.entry = None
                    return
                self.pending.append(crossing)
                self.log.append({'event': 'crossing', 't': t, 'anchor': crossing['anchor'],
                                 'length_m': round(self.dist[i] - self.dist[self.entry], 1)})
            self.entry = None

    def _known(self, stretch: list[tuple[float, float]]) -> bool:
        """True when most of this stretch lies within 5 m of a stretch already looped."""
        if not stretch:
            return False
        for old in self.closed + [c['stretch'] for c in self.pending]:
            if not old:
                continue
            near = sum(min(math.hypot(p[0] - q[0], p[1] - q[1]) for q in old) < 5.0
                       for p in stretch)
            if near > len(stretch) / 2:
                return True
        return False

    def plan(self, grid: dict[str, Any], est: tuple[float, float]
             ) -> list[tuple[float, float]] | None:
        """Return a route to the oldest reachable pending crossing's anchor, or None."""
        if not self.pending or grid['width'] == 0:
            return None
        cells, res, x0, y0 = grid_array(grid)
        h, w = cells.shape
        free = cells == FREE
        # Inflate obstacles (occupied cells), as the explorer does; unknown is not traversable.
        wall = ndimage.distance_transform_edt(cells != OCCUPIED) * res
        base = free & (wall > self.inflation)
        # Keep to the corridor's middle: up to 4x the cost within 0.8 m of the inflation edge.
        penalty = (1.0 + 3.0 * np.clip((self.inflation + 0.8 - wall) / 0.8, 0.0, 1.0)).ravel()
        idx = np.arange(h * w).reshape(h, w)

        def cell(p: tuple[float, float]) -> tuple[int, int]:
            return int(math.floor(p[1] / res)) - y0, int(math.floor(p[0] / res)) - x0

        start = cell(est)
        for k, crossing in enumerate(self.pending):
            ok = base.copy()
            yy, xx = np.mgrid[0:h, 0:w]
            for p in crossing['stretch']:
                cy, cx = cell(p)
                ok &= (yy - cy) ** 2 + (xx - cx) ** 2 > (self.clearance / res) ** 2
            goal = cell(crossing['anchor'])
            inside = all(0 <= c[0] < h and 0 <= c[1] < w for c in (start, goal))
            if not inside:
                continue
            # The robot's and the anchor's own cells may sit in inflation: let them through.
            for c in (start, goal):
                ok[max(c[0] - 2, 0):c[0] + 3, max(c[1] - 2, 0):c[1] + 3] |= free[
                    max(c[0] - 2, 0):c[0] + 3, max(c[1] - 2, 0):c[1] + 3]
            rows, cols, wts = [], [], []
            for dy, dx in ((0, 1), (1, 0), (1, 1), (1, -1)):
                sa = (slice(0, h - dy), slice(max(0, -dx), w - max(0, dx)))
                sb = (slice(dy, h), slice(max(0, dx), w - max(0, -dx)))
                m = ok[sa] & ok[sb]
                rows.append(idx[sa][m])
                cols.append(idx[sb][m])
                wts.append(math.hypot(dx, dy) * res * 0.5 *
                           (penalty[idx[sa][m]] + penalty[idx[sb][m]]))
            graph = coo_matrix((np.concatenate(wts), (np.concatenate(rows), np.concatenate(cols))),
                               shape=(h * w, h * w)).tocsr()
            s, g = idx[start], idx[goal]
            d, pred = dijkstra(graph, directed=False, indices=s, return_predecessors=True,
                               limit=self.max_route)
            if not math.isfinite(d[g]):
                continue
            path, n = [], g
            while n != s and n >= 0:
                path.append(n)
                n = pred[n]
            path.reverse()
            route = [((n % w + x0 + 0.5) * res, (n // w + y0 + 0.5) * res) for n in path[::2]]
            route.append(tuple(crossing['anchor']))
            self.active = self.pending.pop(k)
            # A retry counts against the limit only when the last one made no progress.
            if float(d[g]) < self.active.get('route_m', math.inf) - 10.0:
                self.active['attempts'] = 0
            self.active['route_m'] = float(d[g])
            self.active['attempts'] += 1
            self.log.append({'event': 'loop_goal' if self.active['attempts'] == 1 else 'replan',
                             'anchor': self.active['anchor'], 'route_m': round(float(d[g]), 1)})
            return route
        return None

    def requeue(self, t: float, max_attempts: int = 5) -> None:
        """Put the active loop back to be planned again, or drop it after max_attempts."""
        if self.active is None:
            return
        if self.active['attempts'] >= max_attempts:
            self.abandon(t, 'attempts')
        else:
            self.pending.insert(0, self.active)
            self.active = None

    def reached(self, est: tuple[float, float], t: float) -> bool:
        """True (once) when the active anchor is reached."""
        if self.active and math.hypot(est[0] - self.active['anchor'][0],
                                      est[1] - self.active['anchor'][1]) < self.reach:
            self.log.append({'event': 'loop_reached', 't': t, 'anchor': self.active['anchor']})
            self.closed.append(self.active['stretch'])
            self.active = None
            return True
        return False

    def abandon(self, t: float, why: str) -> None:
        """Drop the active loop goal."""
        if self.active:
            self.log.append({'event': 'loop_abandoned', 't': t, 'why': why,
                             'anchor': self.active['anchor']})
            self.active = None
