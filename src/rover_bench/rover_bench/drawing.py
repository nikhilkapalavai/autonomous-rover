"""Draws a course and the path a rover took through it."""

import math

import matplotlib
matplotlib.use('Agg')
from matplotlib import patches  # noqa: E402

from rover_sim.course import Leg, Walker  # noqa: E402
from rover_sim.geometry import Circle, corners  # noqa: E402

OBSTACLE = '#c9c7c0'
MOVER = '#e0a184'


def draw_course(axes, course):
    for shape in [*course.boxes, *course.circles]:
        if isinstance(shape, Circle):
            axes.add_patch(patches.Circle((shape.x, shape.y), shape.radius, color=OBSTACLE, lw=0))
        else:
            axes.add_patch(patches.Polygon(corners(shape), color=OBSTACLE, lw=0))
    for mover in course.movers:
        if isinstance(mover, Leg):
            continue
        if isinstance(mover, Walker):
            axes.plot([p[1] for p in mover.path], [p[2] for p in mover.path], color=MOVER, lw=0.8, ls=':')
            spot = mover.at(0)
            axes.add_patch(patches.Circle((spot.x, spot.y), mover.radius, color=MOVER, alpha=0.55, lw=0))
            continue
        length = math.dist((mover.x1, mover.y1), (mover.x2, mover.y2))
        axes.plot([mover.x1, mover.x2], [mover.y1, mover.y2], color=MOVER, lw=1, ls=':')
        for time in (0, length / mover.speed):
            spot = mover.at(time)
            axes.add_patch(patches.Circle((spot.x, spot.y), mover.radius, color=MOVER,
                                          alpha=0.55, lw=0))
    axes.plot(*course.start[:2], marker='o', color='#333333', ms=5, ls='')
    axes.add_patch(patches.Circle(course.goal, 0.2, fill=False, color='#333333', lw=1.2))
    axes.set_xlim(-0.12, course.width + 0.12)
    axes.set_ylim(-0.12, course.depth + 0.12)
    axes.set_aspect('equal')
    axes.axis('off')


def draw_trail(axes, trail, **style):
    axes.plot([p[0] for p in trail], [p[1] for p in trail],
              **{'lw': 2, 'solid_capstyle': 'round', **style})
