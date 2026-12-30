"""Follows a person using only the lidar.

The lidar is near the floor, so a person looks like one or two small round
things: their lower legs. This finds leg-sized objects, joins pairs that are
close together into one person, and keeps following the person it locked on to.

It can't tell people apart. If someone walks between the rover and the person
it is following, it relies on where that person was heading to pick them up again.
If it loses them completely, it follows the next thing it sees walking.
"""

import math

import numpy as np

from rover_nav.tracking import find_objects

LEG_SMALLEST, LEG_LARGEST = 0.03, 0.22
LEGS_APART = 0.50
FURTHEST = 2.5  # metres
WALKING = 0.08  # m/s: slower than this may just be noise


def stands_alone(group, ranges):
    """True if whatever is seen on both sides of an object is further away than it is.

    That holds for a leg. It doesn't for a piece of wall seen at an angle, where one
    side is always nearer.
    """
    count = len(ranges)
    before, after = ranges[(group[0] - 1) % count], ranges[(group[-1] + 1) % count]
    return before > ranges[group[0]] + 0.05 and after > ranges[group[-1]] + 0.05


def find_people(points, lidar):
    """Possible people, in the same form as tracking.find_objects.

    lidar is where the points were measured from. Beyond about 2 m too few beams hit a
    leg to recognise it, and walls start to break up into leg-sized pieces.
    """
    ranges = np.hypot(*(points - np.asarray(lidar)).T)
    legs = [found for found in find_objects(points, split_gap=0.10, max_size=LEG_LARGEST)
            if math.hypot(*found[2]) >= LEG_SMALLEST
            and ranges[found[0]].min() < FURTHEST and stands_alone(found[0], ranges)]
    people, used = [], set()
    pairs = sorted((math.dist(a[1], b[1]), i, j)
                   for i, a in enumerate(legs) for j, b in enumerate(legs) if i < j)
    for apart, i, j in pairs:
        if apart > LEGS_APART:
            break
        if i in used or j in used:
            continue
        used |= {i, j}
        group = np.concatenate([legs[i][0], legs[j][0]])
        people.append((group, (legs[i][1] + legs[j][1]) / 2, np.array([0.2, 0.2])))
    # One leg often hides the other, so a single leg may still be a person. The
    # size is set to the same value so that this doesn't look like someone new.
    people += [(group, centre, np.array([0.2, 0.2]))
               for i, (group, centre, _) in enumerate(legs) if i not in used]
    return people


class Follower:
    def __init__(self, distance=0.8, too_close=0.6, give_up_time=20.0):
        self.distance = distance
        self.too_close = too_close  # back away if the person will be this near in a second
        self.give_up_time = give_up_time
        self.state = 'searching'  # searching, following, hidden or lost
        self.target = None  # the number of the track being followed
        self.place = self.velocity = None
        self.seen = None
        self.looked = False  # has it been to where they were last seen?

    def update(self, tracks, rover, time):
        """Choose where to drive. Returns a point, or None to stay put.

        tracks: possible people from the tracker, with positions in a fixed frame.
        rover: the rover's (x, y, heading) in the same frame.
        """
        visible = {track.number: track for track in tracks if track.last_seen == time}
        if self.state in ('searching', 'lost'):
            person = (self.nearest_in_front(visible.values(), rover, time)
                      if self.state == 'searching'
                      else self.nearest_walker(visible.values(), rover[:2], time))
            if person is None:
                return None
            self.lock_on(person, time)
        elif self.target in visible:
            person = visible[self.target]
            if time - max(person.last_moved, person.started) > 4.5:
                # Has it mixed the person up with a table leg? If so, they are walking nearby.
                person = self.nearest_walker(visible.values(), person.position, time, 2.0) or person
            self.lock_on(person, time)
        else:
            person = self.find_again(visible.values(), time)
            if person is not None:
                self.lock_on(person, time)
            elif time - self.seen > self.give_up_time:
                self.state = 'lost'
                return None
            else:
                self.state = 'hidden'

        away = np.array(self.place) - rover[:2]
        gap = float(np.hypot(*away))
        if self.state == 'hidden':
            # Go and look where they were last seen, then on the way they were heading.
            if gap > 0.4 and not self.looked:
                return tuple(self.place)
            self.looked = True
            pace = float(np.hypot(*self.velocity))
            if pace < WALKING:
                return None
            return tuple(self.place + self.velocity / pace * min(0.3 * (time - self.seen), 1.5))
        # People turn round, and they may not look down. Keep out of their way.
        soon = self.place + self.velocity - rover[:2]
        gap_soon = float(np.hypot(*soon))
        if min(gap, gap_soon) < self.too_close:
            if gap_soon < 0.05:
                soon, gap_soon = away, gap
            return tuple(self.place + self.velocity - soon / gap_soon * (self.distance + 0.2))
        if gap < self.distance + 0.05:
            return None
        return tuple(self.place - away / gap * self.distance)

    def lock_on(self, track, time):
        self.state, self.target, self.seen, self.looked = 'following', track.number, time, False
        self.place, self.velocity = track.position.copy(), track.velocity.copy()

    def nearest_in_front(self, tracks, rover, time):
        best, best_gap = None, 2.0
        for track in tracks:
            x, y = track.position - np.array(rover[:2])
            bearing = math.remainder(math.atan2(y, x) - rover[2], 2 * math.pi)
            gap = math.hypot(x, y)
            if gap < best_gap and abs(bearing) < 0.6 and time - track.started >= 0.4:
                best, best_gap = track, gap
        return best

    def nearest_walker(self, tracks, place, time, reach=math.inf):
        """The nearest thing that is clearly walking, no further than reach from a place."""
        best, best_gap = None, reach
        for track in tracks:
            if not track.history:
                continue  # only just appeared
            then, before = track.history[0]
            walked = math.dist(track.position, before)
            gap = math.dist(track.position, place)
            if (gap < best_gap and time - then >= 1.0 and walked > 0.12
                    and math.hypot(*track.velocity) >= WALKING):
                best, best_gap = track, gap
        return best

    def find_again(self, tracks, time):
        """Someone who turned up about where the person should be by now."""
        hidden_for = time - self.seen
        expected = self.place + self.velocity * min(hidden_for, 2.0)
        reach = min(0.35 + 0.3 * hidden_for, 1.5)
        best, best_gap = None, reach
        for track in tracks:
            gap = math.dist(track.position, expected)
            # After a moment, only trust things that move, so it doesn't lock on
            # to a table leg.
            if hidden_for > 1.0 and math.hypot(*track.velocity) < WALKING:
                continue
            if gap < best_gap:
                best, best_gap = track, gap
        if best is None and hidden_for > 4.0:
            best = self.nearest_walker(tracks, self.place, time, 0.35 + 0.4 * hidden_for)
        return best
