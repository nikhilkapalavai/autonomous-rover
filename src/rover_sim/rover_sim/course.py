"""Random test rooms. The same seed always gives the same room."""

import bisect
import heapq
import math
import random
from dataclasses import dataclass, field, replace

import numpy as np

from rover_sim.geometry import Box, Circle, ROVER_WIDTH, distance_to_shape

WALL_THICKNESS = 0.1
CELL = 0.05
# A course counts as solvable if a 40 cm wide robot could get through.
SOLVABLE_RADIUS = 0.20


@dataclass(frozen=True)
class Mover:
    """A round obstacle that goes back and forth between two points."""

    x1: float
    y1: float
    x2: float
    y2: float
    radius: float
    speed: float

    def at(self, time):
        length = math.hypot(self.x2 - self.x1, self.y2 - self.y1)
        travelled = (time * self.speed) % (2 * length)
        part = min(travelled, 2 * length - travelled) / length
        return Circle(self.x1 + part * (self.x2 - self.x1),
                      self.y1 + part * (self.y2 - self.y1), self.radius)


@dataclass(frozen=True)
class Walker:
    """A round obstacle that wanders: it turns, changes speed, stops and starts.

    path holds (time, x, y) for every point where it changes what it is doing.
    """

    path: tuple
    radius: float

    def at(self, time):
        later = min(max(bisect.bisect_right(self.path, (time, math.inf)), 1), len(self.path) - 1)
        (time1, x1, y1), (time2, x2, y2) = self.path[later - 1], self.path[later]
        part = min(max((time - time1) / (time2 - time1), 0.0), 1.0)
        return Circle(x1 + part * (x2 - x1), y1 + part * (y2 - y1), self.radius)

    def distance(self, time):
        """How far it has walked by a certain time."""
        total = 0.0
        for (time1, x1, y1), (time2, x2, y2) in zip(self.path, self.path[1:]):
            if time <= time1:
                break
            total += math.hypot(x2 - x1, y2 - y1) * min((time - time1) / (time2 - time1), 1.0)
        return total


@dataclass(frozen=True)
class Sped:
    """Another obstacle, played faster. For testing on behaviour nothing was tuned for."""

    mover: object
    times: float

    def at(self, time):
        return self.mover.at(time * self.times)


@dataclass(frozen=True)
class Leg:
    """One lower leg of a person walking along a path."""

    walk: Walker
    side: int  # 1 = left, -1 = right

    STEP_LENGTH = 0.45
    radius = 0.055

    def at(self, time):
        body, soon = self.walk.at(time), self.walk.at(time + 0.4)
        before = self.walk.at(time - 0.4)
        dx, dy = soon.x - before.x, soon.y - before.y
        moving = math.hypot(dx, dy)
        heading = math.atan2(dy, dx) if moving > 1e-6 else 0.0
        swing = 0.0
        if moving > 1e-3:
            stride = self.walk.distance(time) / self.STEP_LENGTH * math.pi
            swing = 0.14 * min(moving / 0.08, 1.0) * math.sin(stride) * self.side
        cos, sin = math.cos(heading), math.sin(heading)
        return Circle(body.x + swing * cos - 0.09 * self.side * sin,
                      body.y + swing * sin + 0.09 * self.side * cos, self.radius)


@dataclass(frozen=True)
class Course:
    seed: int
    width: float
    depth: float
    start: tuple  # x, y, heading
    goal: tuple  # x, y
    shortest_path: float
    boxes: tuple = field(default_factory=tuple)
    circles: tuple = field(default_factory=tuple)
    movers: tuple = field(default_factory=tuple)

    def shapes(self, time=0.0):
        return [*self.boxes, *self.circles, *(mover.at(time) for mover in self.movers)]


class Grid:
    """The room as a grid of squares, for finding routes."""

    def __init__(self, width, depth, shapes):
        self.columns = round(width / CELL)
        self.rows = round(depth / CELL)
        xs = (np.arange(self.columns) + 0.5) * CELL
        ys = (np.arange(self.rows) + 0.5) * CELL
        self.centres = np.stack(np.meshgrid(xs, ys, indexing='ij'), axis=-1)
        self.gap = np.full((self.columns, self.rows), np.inf)
        for shape in shapes:
            self.gap = np.minimum(self.gap, distance_to_shape(self.centres, shape))

    def cell(self, x, y):
        return (min(max(int(x / CELL), 0), self.columns - 1),
                min(max(int(y / CELL), 0), self.rows - 1))

    def route(self, start, goal, radius):
        """Shortest route for a round robot, as a list of points, or None."""
        free = self.gap >= radius
        start_cell, goal_cell = self.cell(*start), self.cell(*goal)
        if not (free[start_cell] and free[goal_cell]):
            return None
        best = {start_cell: 0.0}
        came_from = {}
        queue = [(0.0, start_cell)]
        done = set()
        while queue:
            _, cell = heapq.heappop(queue)
            if cell == goal_cell:
                break
            if cell in done:
                continue
            done.add(cell)
            for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1), (1, 1), (1, -1), (-1, 1), (-1, -1)):
                other = (cell[0] + dx, cell[1] + dy)
                if not (0 <= other[0] < self.columns and 0 <= other[1] < self.rows):
                    continue
                if not free[other] or other in done:
                    continue
                cost = best[cell] + math.hypot(dx, dy)
                if cost < best.get(other, math.inf):
                    best[other] = cost
                    came_from[other] = cell
                    to_goal = math.hypot(goal_cell[0] - other[0], goal_cell[1] - other[1])
                    heapq.heappush(queue, (cost + to_goal, other))
        else:
            return None
        cells = [goal_cell]
        while cells[-1] != start_cell:
            cells.append(came_from[cells[-1]])
        points = [tuple(self.centres[cell]) for cell in reversed(cells)]
        points[0], points[-1] = tuple(start), tuple(goal)
        return self._shorten(points, free)

    def _shorten(self, points, free):
        """Cut corners wherever a straight line between two points is free."""
        result = [points[0]]
        index = 0
        while index < len(points) - 1:
            further = len(points) - 1
            while further > index + 1 and not self._line_is_free(points[index], points[further], free):
                further -= 1
            result.append(points[further])
            index = further
        return result

    def _line_is_free(self, a, b, free):
        count = max(int(math.dist(a, b) / (CELL / 2)), 1) + 1
        line = np.linspace(a, b, count)
        columns = np.clip((line[:, 0] / CELL).astype(int), 0, self.columns - 1)
        rows = np.clip((line[:, 1] / CELL).astype(int), 0, self.rows - 1)
        return bool(free[columns, rows].all())


def route_length(points):
    return sum(math.dist(a, b) for a, b in zip(points, points[1:]))


def outer_walls(width, depth):
    t = WALL_THICKNESS
    return [
        Box(width / 2, -t / 2, width + 2 * t, t),
        Box(width / 2, depth + t / 2, width + 2 * t, t),
        Box(-t / 2, depth / 2, t, depth),
        Box(width + t / 2, depth / 2, t, depth),
    ]


def _try_course(rng, seed):
    width, depth = rng.uniform(6.0, 8.0), rng.uniform(5.0, 7.0)
    boxes = outer_walls(width, depth)
    for _ in range(rng.randint(0, 2)):
        reach = rng.uniform(0.35, 0.6)
        if rng.random() < 0.5:
            length, x = reach * depth, rng.uniform(0.3, 0.7) * width
            y = length / 2 if rng.random() < 0.5 else depth - length / 2
            boxes.append(Box(x, y, WALL_THICKNESS, length))
        else:
            length, y = reach * width, rng.uniform(0.3, 0.7) * depth
            x = length / 2 if rng.random() < 0.5 else width - length / 2
            boxes.append(Box(x, y, length, WALL_THICKNESS))

    circles = []
    for _ in range(rng.randint(8, 14)):
        x, y = rng.uniform(0.3, width - 0.3), rng.uniform(0.3, depth - 0.3)
        if rng.random() < 0.6:
            boxes.append(Box(x, y, rng.uniform(0.15, 0.7), rng.uniform(0.15, 0.5),
                             rng.uniform(0, math.pi)))
        else:
            circles.append(Circle(x, y, rng.uniform(0.08, 0.3)))

    grid = Grid(width, depth, boxes + circles)

    def random_spot(gap):
        spots = np.argwhere(grid.gap >= gap)
        if len(spots) == 0:
            return None
        return tuple(float(v) for v in grid.centres[tuple(spots[rng.randrange(len(spots))])])

    start, goal = random_spot(0.4), random_spot(0.4)
    if start is None or goal is None or math.dist(start, goal) < 4.0:
        return None
    if grid.route(start, goal, SOLVABLE_RADIUS) is None:
        return None
    shortest = grid.route(start, goal, ROVER_WIDTH / 2)

    movers = []
    for _ in range(rng.randint(0, 2)):
        for _ in range(30):
            radius = rng.uniform(0.1, 0.2)
            a, b = random_spot(radius + 0.05), random_spot(radius + 0.05)
            if a is None or b is None or not 1.0 <= math.dist(a, b) <= 2.5:
                continue
            line = np.linspace(a, b, 40)
            if min(np.hypot(*(line - end).T).min() for end in (start, goal)) < 0.8:
                continue
            if all(grid.gap[grid.cell(*point)] >= radius for point in line):
                movers.append(Mover(*a, *b, radius, rng.uniform(0.05, 0.12)))
                break

    return Course(seed, width, depth, (*start, rng.uniform(-math.pi, math.pi)), goal,
                  route_length(shortest), tuple(boxes), tuple(circles), tuple(movers))


WALK_TIME = 200.0


def _make_walker(rng, grid, start, goal):
    """A walker that stays off the fixed obstacles, the start and the goal."""
    radius = rng.uniform(0.1, 0.18)
    spots = np.argwhere(grid.gap >= radius + 0.05)

    def leg_is_clear(a, b):
        line = np.linspace(a, b, 40)
        if min(np.hypot(*(line - end).T).min() for end in (start, goal)) < 0.7:
            return False
        return all(grid.gap[grid.cell(*point)] >= radius for point in line)

    here = None
    for _ in range(200):
        spot = tuple(float(v) for v in grid.centres[tuple(spots[rng.randrange(len(spots))])])
        if leg_is_clear(spot, spot):
            here = spot
            break
    if here is None:
        return None
    time, path = 0.0, [(0.0, *here)]
    while time < WALK_TIME:
        there = here
        for _ in range(60):
            angle, length = rng.uniform(-math.pi, math.pi), rng.uniform(0.4, 2.0)
            spot = (here[0] + length * math.cos(angle), here[1] + length * math.sin(angle))
            if leg_is_clear(here, spot):
                there = spot
                break
        time += math.dist(here, there) / rng.uniform(0.06, 0.2)
        path.append((time, *there))
        time += rng.uniform(0.5, 4.0) if rng.random() < 0.5 else 0.01
        path.append((time, *there))
        here = there
    return Walker(tuple(path), radius)


def _make_person(rng, grid, start):
    """Someone strolling from place to place, starting in front of the rover."""
    here = None
    for turn in np.linspace(0, math.pi, 13):
        for angle in (start[2] + turn, start[2] - turn):
            spot = (start[0] + 0.9 * math.cos(angle), start[1] + 0.9 * math.sin(angle))
            in_view = all(grid.gap[grid.cell(*point)] > 0.05
                          for point in np.linspace(start[:2], spot, 30))
            if here is None and in_view and grid.route(start[:2], spot, 0.25):
                here, facing = spot, angle
    if here is None:
        return None
    spots = np.argwhere(grid.gap >= 0.35)
    time, path = 3.0, [(0.0, *here), (3.0, *here)]
    while time < WALK_TIME:
        there = tuple(float(v) for v in grid.centres[tuple(spots[rng.randrange(len(spots))])])
        route = grid.route(here, there, 0.3) or grid.route(here, there, 0.22)
        if route is None or math.dist(here, there) < 1.5:
            continue
        for a, b in zip(route, route[1:]):
            if math.dist(a, b) > 1e-6:
                time += math.dist(a, b) / rng.uniform(0.15, 0.24)
                path.append((time, *b))
        here = there
        if rng.random() < 0.5:
            time += rng.uniform(1.0, 4.0)
            path.append((time, *here))
    return Walker(tuple(path), 0.15), facing


KINDS = ('normal', 'busy', 'follow')


def make_course(seed, kind='normal'):
    """Build the room for a seed, skipping layouts that have no route.

    normal: 0 to 2 obstacles that move back and forth.
    busy: the same room with 2 to 4 walkers instead.
    follow: the same room with a person to follow, who starts in front of the rover.
    """
    if kind not in KINDS:
        raise ValueError(f'Unknown kind of course: {kind}')
    rng = random.Random(seed)
    course = None
    while course is None:
        course = _try_course(rng, seed)
    if kind == 'normal':
        return course
    rng = random.Random(f'{kind} {seed}')
    grid = Grid(course.width, course.depth, [*course.boxes, *course.circles])
    if kind == 'follow':
        person, facing = _make_person(rng, grid, course.start)
        return replace(course, start=(*course.start[:2], facing),
                       movers=(Leg(person, 1), Leg(person, -1)))
    walkers = [_make_walker(rng, grid, course.start[:2], course.goal)
               for _ in range(rng.randint(2, 4))]
    return replace(course, movers=tuple(walker for walker in walkers if walker is not None))
