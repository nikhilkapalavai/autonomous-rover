"""Following a person, in the quick simulator."""

import numpy as np
import pytest

from rover_bench.quick_follow import follow
from rover_nav.follow import Follower, find_people
from rover_nav.tracking import Track


# Six rooms in a row, not six that happen to work. It does lose people sometimes, so how
# often it keeps up is checked over more rooms by quick_follow --min-success.
@pytest.mark.parametrize('seed', range(2000, 2006))
def test_follows_a_person_without_touching_them(seed):
    run = follow(seed, seconds=40)
    assert run['closest'] > 0
    assert run['in_sight'] > 0.3


def leg(x, y):
    angles = np.linspace(np.pi / 2, 3 * np.pi / 2, 7)  # the side facing the lidar
    return np.stack([x + 0.055 * np.cos(angles), y + 0.055 * np.sin(angles)], axis=-1)


def test_finds_two_legs_in_front_of_a_wall():
    wall = np.stack([np.full(40, 2.4), np.linspace(-1.5, 1.5, 40)], axis=-1)
    scan = np.concatenate([wall[wall[:, 1] < -0.3], leg(1.0, -0.12), wall[np.abs(wall[:, 1]) < 0.1],
                           leg(1.0, 0.12), wall[wall[:, 1] > 0.3]])
    people = find_people(scan, (0.0, 0.0))
    assert len(people) == 1
    assert np.allclose(people[0][1], (0.97, 0.0), atol=0.05)


def test_a_piece_of_wall_is_not_a_leg():
    """Seen at an angle, far walls break up into leg-sized pieces.

    The end of a wall can still look like a leg, but it doesn't walk.
    """
    along = np.concatenate([np.linspace(k * 0.3, k * 0.3 + 0.12, 4) for k in range(5)])
    wall = np.stack([0.5 + along, np.full(20, 1.0)], axis=-1)
    assert all(centre[0] < 0.6 for _, centre, _ in find_people(wall, (0.0, 0.0)))


def test_backs_away_when_the_person_turns_round():
    follower, rover = Follower(), (0.0, 0.0, 0.0)
    person = Track(1, np.array([0.8, 0.0, 0.0, 0.0]), np.eye(4), np.array([0.2, 0.2]), 0.0, 1.0)
    assert follower.update([person], rover, 1.0) is None  # a good distance, so stay
    person.state, person.last_seen = np.array([0.7, 0.0, -0.2, 0.0]), 2.0
    place = follower.update([person], rover, 2.0)
    assert place is not None and place[0] < -0.2
