import math

import numpy as np
import pytest

from rover_nav.explore import FREE, UNKNOWN, WALL, RoomToExplore, next_place


def corridor():
    """The rover is in a corridor. A side room is close by; the far end is open."""
    cells = np.full((100, 40), UNKNOWN)
    cells[2:80, 18:26] = FREE
    cells[2:80, 17] = cells[2:80, 26] = WALL
    cells[1, 17:27] = WALL
    cells[20:28, 26:32] = FREE  # doorway into a side room
    cells[19, 26:33] = cells[28, 26:33] = WALL
    return cells


def test_finds_the_unexplored_openings():
    room = RoomToExplore(corridor(), 0.05, (0, 0), (1.5, 1.1))
    points = sorted(frontier['point'] for frontier in room.frontiers)
    assert len(points) == 2
    assert points[0] == pytest.approx((1.2, 1.5), abs=0.3)
    assert points[1][0] > 3.5


def test_nothing_left_when_everything_is_known():
    cells = np.full((60, 60), WALL)
    cells[5:55, 5:55] = FREE
    room = RoomToExplore(cells, 0.05, (0, 0), (1.5, 1.5))
    assert next_place(room) is None


def test_skips_places_that_could_not_be_reached():
    room = RoomToExplore(corridor(), 0.05, (0, 0), (1.5, 1.1))
    first = next_place(room, 'nearest')
    second = next_place(room, 'nearest', avoid=[first])
    assert math.dist(first, second) > 1


def test_rules_can_disagree():
    """Nearest takes the closer opening; advantage weighs how remote each one is."""
    room = RoomToExplore(corridor(), 0.05, (0, 0), (2.4, 1.1))
    by_distance = min(room.frontiers, key=lambda f: f['distance'])
    by_advantage = max(room.frontiers, key=lambda f: f['average'] - f['distance'])
    assert next_place(room, 'nearest') == by_distance['point']
    assert next_place(room, 'advantage') == by_advantage['point']


def test_unreachable_openings_are_ignored():
    cells = corridor()
    cells[40, 18:26] = WALL  # blocks the far end
    room = RoomToExplore(cells, 0.05, (0, 0), (1.5, 1.1))
    assert [f for f in room.frontiers if f['point'][0] > 2.1] == []
