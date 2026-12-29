"""A quick 2D stand-in for Webots, for tuning and automated tests.

It has no real physics, so final results always come from Webots.
"""

import math

import numpy as np

from rover_sim.course import CELL, Grid
from rover_sim.geometry import Circle, corners, distance_to_shape, rover_clearance

BEAMS = 360
MAX_RANGE = 12.0
LIDAR_NOISE = 0.015


def cast_rays(x, y, angles, shapes):
    """Distance from (x, y) to the nearest shape along each angle."""
    directions = np.stack([np.cos(angles), np.sin(angles)], axis=-1)
    distances = np.full(len(angles), np.inf)
    starts, ends = [], []
    for shape in shapes:
        if isinstance(shape, Circle):
            offset = np.array([shape.x - x, shape.y - y])
            along = directions @ offset
            inside = shape.radius**2 - (offset @ offset - along**2)
            hit = along - np.sqrt(np.maximum(inside, 0))
            distances = np.where((inside >= 0) & (hit > 0), np.minimum(distances, hit), distances)
        else:
            points = corners(shape)
            starts.append(points)
            ends.append(np.roll(points, -1, axis=0))
    if starts:
        start = np.concatenate(starts) - (x, y)
        side = np.concatenate(ends) - (x, y) - start
        dx, dy = directions[:, :1], directions[:, 1:]
        cross = dx * side[:, 1] - dy * side[:, 0]
        with np.errstate(divide='ignore', invalid='ignore'):
            along = (start[:, 0] * side[:, 1] - start[:, 1] * side[:, 0]) / cross
            part = (start[:, 0] * dy - start[:, 1] * dx) / cross
        along = np.where((along > 0) & (part >= 0) & (part <= 1), along, np.inf)
        distances = np.minimum(distances, along.min(axis=1))
    return distances


class FastSim:
    def __init__(self, course, max_accel=0.5, max_turn_accel=3.0, delay=0.1):
        self.course = course
        self.x, self.y, self.heading = course.start
        self.speed = self.turn = 0.0
        self.time = self.distance = 0.0
        self.max_accel, self.max_turn_accel = max_accel, max_turn_accel
        self.delay = delay  # how late each command takes effect
        self.command = (0.0, 0.0)
        self.random = np.random.default_rng(course.seed)
        self.angles = np.linspace(-math.pi, math.pi, BEAMS, endpoint=False)
        self.closest = self.clearance()

    def clearance(self, limit=0.5):
        """Gap to the nearest shape, or limit if everything is further away."""
        nearest = limit
        for shape in self.course.shapes(self.time):
            if distance_to_shape((self.x, self.y), shape) < nearest + 0.17:
                nearest = min(nearest, rover_clearance(self.x, self.y, self.heading, shape))
        return nearest

    def scan_points(self):
        """Lidar hits as (x, y) points seen from the rover, x forward and y left."""
        ranges = cast_rays(self.x, self.y, self.heading + self.angles, self.course.shapes(self.time))
        ranges = ranges + self.random.normal(0, LIDAR_NOISE, len(ranges))
        seen = ranges < MAX_RANGE
        return (ranges[:, None] * np.stack([np.cos(self.angles), np.sin(self.angles)], axis=-1))[seen]

    def step(self, speed, turn, duration=0.1):
        parts = 5
        dt = duration / parts
        late, self.command = self.command, (speed, turn)
        for part in range(parts):
            speed, turn = late if part * dt < self.delay - 1e-9 else self.command
            self.speed += np.clip(speed - self.speed, -self.max_accel * dt, self.max_accel * dt)
            self.turn += np.clip(turn - self.turn, -self.max_turn_accel * dt, self.max_turn_accel * dt)
            self.heading += self.turn * dt
            self.x += self.speed * math.cos(self.heading) * dt
            self.y += self.speed * math.sin(self.heading) * dt
            self.distance += abs(self.speed) * dt
            self.time += dt
        self.closest = min(self.closest, self.clearance())

    def to_world(self, points):
        cos, sin = math.cos(self.heading), math.sin(self.heading)
        return points @ np.array([[cos, sin], [-sin, cos]]) + (self.x, self.y)

    def to_rover(self, points):
        cos, sin = math.cos(self.heading), math.sin(self.heading)
        return (np.asarray(points) - (self.x, self.y)) @ np.array([[cos, -sin], [sin, cos]])


class SeenMap:
    """Remembers where the lidar has hit something and plans around it."""

    def __init__(self, course):
        self.grid = Grid(course.width, course.depth, [])
        self.last_seen = np.full((self.grid.columns, self.grid.rows), -np.inf)

    def add(self, world_points, time):
        cells = (world_points / CELL).astype(int)
        good = ((cells >= 0) & (cells < (self.grid.columns, self.grid.rows))).all(axis=1)
        self.last_seen[tuple(cells[good].T)] = time

    def route(self, start, goal, time, radius=0.17, memory=20.0):
        from scipy.ndimage import distance_transform_edt
        hit = self.last_seen > time - memory
        gap = distance_transform_edt(~hit) * CELL if hit.any() else np.full(hit.shape, np.inf)
        edge = np.minimum.reduce([
            self.grid.centres[..., 0], self.grid.centres[..., 1],
            self.grid.columns * CELL - self.grid.centres[..., 0],
            self.grid.rows * CELL - self.grid.centres[..., 1]])
        self.grid.gap = np.minimum(gap, edge)
        for smaller in (radius + 0.08, radius, 0.12):
            route = self.grid.route(start, goal, smaller)
            if route:
                return route
        return None
