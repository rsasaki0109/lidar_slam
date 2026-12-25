#!/usr/bin/env python3
"""People for the closed loop: they walk about and stop when the robot is right in front of them.

Each person is a box of 0.45 x 0.45 x 1.7 m that walks from one random place of the free floor to
the next, on the shortest way that keeps 0.5 m from walls. A person stops while the robot is
closer than STOP_M in front of them, and after PATIENCE_S goes somewhere else, first back the way
they came. They do not look sideways or behind: there, the robot has to keep clear. They pass
through each other. The simulator moves them (its ``movers``), but does not stop the robot at
them: a contact is the robot's circle touching a person's box, and is only counted.
"""

from __future__ import annotations

import heapq
import math
from pathlib import Path
import random
from typing import Any

SIZE_M, HEIGHT_M = 0.45, 1.7
CELL_M, CLEARANCE_M = 0.5, 0.5
STOP_M, STOP_ANGLE, PATIENCE_S = 1.2, math.radians(60), 6.0
ROBOT_RADIUS_M = 0.25
Point = tuple[float, float]


class Floor:
    """Where people can walk, and the shortest ways across it."""

    def __init__(self, rects: list[list[float]], boxes: list[dict[str, Any]]):
        self.rects = rects
        # The floor's own box is flat; everything else stands on it.
        self.boxes = [b for b in boxes if b['max'][2] > 0.05]
        nx = int(max(r[2] for r in rects) / CELL_M) + 1
        ny = int(max(r[3] for r in rects) / CELL_M) + 1
        self.cells = {(i, j) for i in range(nx) for j in range(ny) if self.free(self.at((i, j)))}

    @staticmethod
    def at(cell: tuple[int, int]) -> Point:
        return (cell[0] + 0.5) * CELL_M, (cell[1] + 0.5) * CELL_M

    def free(self, p: Point) -> bool:
        x, y = p
        if not any(r[0] <= x <= r[2] and r[1] <= y <= r[3] for r in self.rects):
            return False
        return all(math.hypot(max(b['min'][0] - x, x - b['max'][0], 0.0),
                              max(b['min'][1] - y, y - b['max'][1], 0.0)) >= CLEARANCE_M
                   for b in self.boxes)

    def clear(self, a: Point, b: Point) -> bool:
        steps = max(1, int(math.dist(a, b) / 0.25))
        return all((int(x / CELL_M), int(y / CELL_M)) in self.cells for x, y in (
            (a[0] + (b[0] - a[0]) * k / steps, a[1] + (b[1] - a[1]) * k / steps)
            for k in range(steps + 1)))

    def nearest(self, p: Point) -> tuple[int, int]:
        return min(self.cells, key=lambda c: math.dist(self.at(c), p))

    def way(self, start: Point, goal: Point) -> list[Point]:
        """Corners of the way to goal ([] when there is none)."""
        first, last = self.nearest(start), self.nearest(goal)
        cost, before, queue = {first: 0.0}, {}, [(0.0, first)]
        while queue:
            _, cell = heapq.heappop(queue)
            if cell == last:
                break
            for di, dj in ((1, 0), (-1, 0), (0, 1), (0, -1), (1, 1), (1, -1), (-1, 1), (-1, -1)):
                new = (cell[0] + di, cell[1] + dj)
                c = cost[cell] + math.hypot(di, dj)
                if new in self.cells and c < cost.get(new, math.inf):
                    cost[new], before[new] = c, cell
                    heapq.heappush(queue, (c + math.dist(new, last), new))
        if last not in cost:
            return []
        cells = [last]
        while cells[-1] != first:
            cells.append(before[cells[-1]])
        points = [self.at(c) for c in reversed(cells)]
        corners, k = [], 0
        while k < len(points) - 1:
            k = next(n for n in range(len(points) - 1, k, -1)
                     if n == k + 1 or self.clear(points[k], points[n]))
            corners.append(points[k])
        return corners


class Person:
    """One person: where they are, where they walk, how fast."""

    def __init__(self, at: Point, speed: float):
        self.home, self.at, self.speed = at, at, speed
        self.way: list[Point] = []
        self.last_corner = at
        self.waited = 0.0
        self.walking = False


class Beside:
    """Somebody who again and again walks beside the robot and comes closer at a slight angle.

    A test of what random walks seldom show. The person appears 1.3 m to the side of the robot while
    it drives, walks 9 m straight on, about as fast as the robot, so that the two lines cross after
    4 to 8 m, and disappears.
    """

    AWAY = (-50.0, -50.0)

    def __init__(self, floor: Floor, rng: random.Random):
        self.floor, self.random = floor, rng
        self.person = Person(self.AWAY, 1.0)
        self.times: list[float] = []
        self.clock, self.rest, self.left = 0.0, 5.0, 0.0

    def present(self, seconds: float, robot: Point, yaw: float, speed: float) -> bool:
        """Whether the person walks now; places them when the robot drives along."""
        person = self.person
        self.clock += seconds
        if person.at != self.AWAY:
            self.left -= seconds
            if person.way and self.left > 0.0:
                return True
            person.at, person.way, person.waited, self.rest = self.AWAY, [], 0.0, 4.0
            return False
        self.rest -= seconds
        if self.rest > 0.0 or speed < 0.8:
            return False
        for side in self.random.sample((1.0, -1.0), 2):
            turn = yaw - side * math.atan(1.3 / self.random.uniform(4.0, 8.0))
            at = (robot[0] - side * 1.3 * math.sin(yaw), robot[1] + side * 1.3 * math.cos(yaw))
            to = (at[0] + 9.0 * math.cos(turn), at[1] + 9.0 * math.sin(turn))
            if self.floor.clear(at, to):
                person.at, person.last_corner, person.way = at, at, [to]
                person.speed, self.left = self.random.uniform(0.85, 1.15), 20.0
                self.times.append(round(self.clock, 1))
                return True
        self.rest = 0.5
        return False


class People:
    """All people of a run."""

    def __init__(self, rects: list[list[float]], boxes: list[dict[str, Any]], robot: list[float],
                 seed: int, count: int, beside: bool = False):
        self.random = random.Random(seed)
        self.floor = Floor(rects, boxes)
        self.places = sorted(self.floor.cells)
        away = [c for c in self.places if math.dist(self.floor.at(c), robot[:2]) > 5.0]
        self.all = [Person(self.floor.at(self.random.choice(away)), self.random.uniform(0.8, 1.3))
                    for _ in range(count)]
        self.beside = Beside(self.floor, self.random) if beside else None
        if self.beside is not None:
            self.all.append(self.beside.person)
        self.contacts: list[dict[str, float]] = []
        self.touching: set[int] = set()
        self.closest = math.inf
        self.met = 0  # frames with a person within 3 m
        self.rows: list[str] = []

    def movers(self) -> list[dict[str, Any]]:
        h = SIZE_M / 2
        return [{'min': [p.home[0] - h, p.home[1] - h, 0.0],
                 'max': [p.home[0] + h, p.home[1] + h, HEIGHT_M], 'keyframes': []}
                for p in self.all]

    def step(self, seconds: float, robot: Point, yaw: float = 0.0, speed: float = 0.0
             ) -> list[Point]:
        """Walk on; returns everybody's offset from where they started."""
        for person in self.all:
            if self.beside is None or person is not self.beside.person:
                self._walk(person, seconds, robot)
            elif self.beside.present(seconds, robot, yaw, speed):
                self._walk(person, seconds, robot)
        return [(p.at[0] - p.home[0], p.at[1] - p.home[1]) for p in self.all]

    def _walk(self, person: Person, seconds: float, robot: Point) -> None:
        person.walking = False
        if not person.way:
            person.way = self.floor.way(person.at, self.floor.at(self.random.choice(self.places)))
            if not person.way:
                return
        x, y = person.at
        ahead = math.atan2(person.way[0][1] - y, person.way[0][0] - x)
        to_robot = math.atan2(robot[1] - y, robot[0] - x)
        off = abs(math.remainder(to_robot - ahead, math.tau))
        if math.dist(person.at, robot) < STOP_M and off < STOP_ANGLE:
            person.waited += seconds
            if person.waited > PATIENCE_S:
                person.waited, person.way = 0.0, [person.last_corner]
            return
        person.waited = 0.0
        person.walking = True
        left = person.speed * seconds
        while person.way and left > 0.0:
            gap = math.dist(person.at, person.way[0])
            if gap <= left:
                person.at = person.last_corner = person.way.pop(0)
                left -= gap
            else:
                f = left / gap
                person.at = (person.at[0] + f * (person.way[0][0] - person.at[0]),
                             person.at[1] + f * (person.way[0][1] - person.at[1]))
                left = 0.0

    def observe(self, t: float, robot: Point, robot_speed: float) -> None:
        """Count new contacts of the robot, after a step."""
        near = False
        for k, person in enumerate(self.all):
            gap = math.hypot(max(abs(robot[0] - person.at[0]) - SIZE_M / 2, 0.0),
                             max(abs(robot[1] - person.at[1]) - SIZE_M / 2, 0.0)) - ROBOT_RADIUS_M
            self.closest = min(self.closest, gap)
            near |= gap < 3.0
            if gap <= 0.0 and k not in self.touching:
                self.touching.add(k)
                self.contacts.append({
                    't': round(t, 1), 'person': k, 'robot_v': round(robot_speed, 2),
                    'person_v': round(person.speed, 2) if person.walking else 0.0})
            elif gap > 0.1:
                self.touching.discard(k)
        self.met += near
        self.rows.append(f'{t:.1f},' + ','.join(f'{v:.2f}' for p in self.all for v in p.at))

    def summary(self) -> dict[str, Any]:
        out = {'count': len(self.all), 'contacts': self.contacts,
               'closest_m': round(self.closest, 3), 'frames_within_3_m': self.met}
        if self.beside is not None:
            out['walked_beside'] = self.beside.times
        return out

    def write(self, path: Path) -> None:
        header = 't,' + ','.join(f'x{k},y{k}' for k in range(len(self.all)))
        path.write_text('\n'.join([header, *self.rows]) + '\n', encoding='utf-8')
