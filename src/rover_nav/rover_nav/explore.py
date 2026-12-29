"""Decides where to look next when mapping an unknown place.

A frontier is a border between floor the rover has seen and space it hasn't.
Driving to frontiers until none are left maps the whole place. The question is
which one to visit next:

    nearest    the closest one
    advantage  close to the rover now, but far from everywhere else on average.
               Leaving a spot like that for later means a long trip back.
               (Ericson et al., 2025, "Information Gain Is Not All You Need")
"""

import math

import numpy as np
from scipy.ndimage import binary_dilation, distance_transform_edt, label
from scipy.sparse import csr_matrix
from scipy.sparse.csgraph import dijkstra

UNKNOWN, FREE, WALL = -1, 0, 1
ROVER_RADIUS = 0.17
SMALLEST_FRONTIER = 0.30  # metres: ignore gaps too small to matter


class RoomToExplore:
    """A grid map with the parts the rover can reach worked out.

    cells: array of UNKNOWN, FREE or WALL, indexed [column, row].
    size: width of a cell in metres. origin: (x, y) of the map's corner.
    """

    def __init__(self, cells, size, origin, rover):
        self.size, self.origin = size, np.array(origin, dtype=float)
        gap = distance_transform_edt(cells != WALL) * size
        self.open = (cells == FREE) & (gap >= ROVER_RADIUS)
        here = self.nearest_open(rover)
        self.frontiers = []
        self.reachable = np.zeros((0, 2))
        if here is None:
            return

        self.numbers = np.full(cells.shape, -1)
        self.numbers[self.open] = np.arange(self.open.sum())
        self.places = np.argwhere(self.open)
        graph = self.connect()
        self.from_rover = dijkstra(graph, indices=self.numbers[here]) * size
        can_reach = np.isfinite(self.from_rover)
        self.reachable = self.places[can_reach]

        edge = (cells == FREE) & binary_dilation(cells == UNKNOWN)
        groups, count = label(edge, structure=np.ones((3, 3)))
        targets = []
        for group in range(1, count + 1):
            spots = np.argwhere(groups == group)
            if len(spots) * size < SMALLEST_FRONTIER:
                continue
            # Aim for a reachable place close to the middle of the frontier.
            centre = spots[np.argmin(np.hypot(*(spots - spots.mean(axis=0)).T))]
            away = np.hypot(*(self.reachable - centre).T)
            best = int(np.argmin(away))
            if away[best] * size < 0.6:
                targets.append(int(self.numbers[tuple(self.reachable[best])]))
        targets = sorted(set(targets))
        if targets:
            sample = np.flatnonzero(can_reach)[::max(can_reach.sum() // 400, 1)]
            spread = dijkstra(graph, indices=targets)[:, sample] * size
            self.frontiers = [
                {'point': self.to_point(self.places[target]),
                 'distance': float(self.from_rover[target]),
                 'average': float(row[np.isfinite(row)].mean())}
                for target, row in zip(targets, spread)]

    def connect(self):
        """Link each open cell to its open neighbours, for measuring driving distance."""
        starts, ends, lengths = [], [], []
        for dx, dy in ((1, 0), (0, 1), (1, 1), (1, -1)):
            a = self.numbers[:self.numbers.shape[0] - dx]
            b = self.numbers[dx:]
            if dy == 1:
                a, b = a[:, :-1], b[:, 1:]
            elif dy == -1:
                a, b = a[:, 1:], b[:, :-1]
            both = (a >= 0) & (b >= 0)
            starts.append(a[both])
            ends.append(b[both])
            lengths.append(np.full(both.sum(), math.hypot(dx, dy)))
        starts, ends = np.concatenate(starts), np.concatenate(ends)
        lengths = np.concatenate(lengths)
        count = len(self.places)
        graph = csr_matrix((lengths, (starts, ends)), shape=(count, count))
        return graph + graph.T

    def nearest_open(self, point):
        cells = np.argwhere(self.open)
        if len(cells) == 0:
            return None
        cell = (np.array(point[:2]) - self.origin) / self.size - 0.5
        away = np.hypot(*(cells - cell).T)
        best = int(np.argmin(away))
        return tuple(cells[best]) if away[best] * self.size < 0.5 else None

    def to_point(self, cell):
        return tuple(float(v) for v in (np.array(cell) + 0.5) * self.size + self.origin)


def next_place(room, rule='advantage', avoid=()):
    """Pick the next place to drive to, or None if there is nothing left to see.

    avoid: points that couldn't be reached before.
    """
    choices = [frontier for frontier in room.frontiers
               if all(math.dist(frontier['point'], point) > 0.4 for point in avoid)]
    if not choices:
        return None
    if rule == 'nearest':
        return min(choices, key=lambda f: f['distance'])['point']
    if rule == 'advantage':
        return max(choices, key=lambda f: f['average'] - f['distance'])['point']
    raise ValueError(f'Unknown rule: {rule}')
