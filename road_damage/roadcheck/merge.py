"""Joins finds from many photos and trips into one list of defects."""
import math
from dataclasses import dataclass, field

import numpy as np
from scipy.optimize import linear_sum_assignment

from roadcheck.place import on_ground, on_map

FURTHEST = 25.0      # metres; further away, the position is too uncertain to use
SAME_PLACE = 8.0     # metres; GPS and camera tilt are each a few metres out
SAME_WAY = 60.0      # degrees; the other side of the road is a different lane


@dataclass
class Defect:
    kind: str
    road: str
    heading: float
    finds: list = field(default_factory=list)     # (east, north, confidence, area, shot, box)
    chances: int = 0                              # photos that should have shown it

    def _mean(self, i):
        weights = [f[2] for f in self.finds]
        return float(np.average([f[i] for f in self.finds], weights=weights))

    @property
    def east(self):
        return self._mean(0)

    @property
    def north(self):
        return self._mean(1)

    @property
    def area(self):
        return self._mean(3)

    @property
    def confidence(self):
        return self._mean(2)

    @property
    def photos(self):
        return {f[4].name for f in self.finds}

    @property
    def trips(self):
        return {f[4].trip for f in self.finds}


def turn(a, b):
    """The angle between two headings, from 0 to 180 degrees."""
    return abs((a - b + 180) % 360 - 180)


def merge(photos, cameras):
    """photos: a list of (shot, finds). cameras: the camera of each photo, by its name.

    Each photo's finds are matched to the defects known so far so that the total distance is
    smallest. This is the method the rover uses to keep track of moving obstacles. Two finds
    in one photo can never become the same defect.
    """
    defects = []
    for shot, boxes in photos:
        placed = []
        for box in boxes:
            spot = on_ground(box, cameras[shot.name])
            if spot and spot[0] <= FURTHEST:
                placed.append((*on_map(spot[0], spot[1], shot), box.confidence, spot[2], shot, box))
        known = list(defects)
        cost = np.full((len(placed), len(known)), 1e6)
        for i, find in enumerate(placed):
            for j, defect in enumerate(known):
                away = math.hypot(find[0] - defect.east, find[1] - defect.north)
                if (defect.kind == find[5].kind and away <= SAME_PLACE
                        and turn(defect.heading, shot.heading) <= SAME_WAY):
                    cost[i, j] = away
        rows, columns = linear_sum_assignment(cost)
        matched = {i: known[j] for i, j in zip(rows, columns) if cost[i, j] < 1e6}
        for i, find in enumerate(placed):
            if i in matched:
                matched[i].finds.append(find)
            else:
                defects.append(Defect(find[5].kind, shot.road, shot.heading, [find]))
    for defect in defects:
        defect.chances = sum(in_view(defect, shot) or shot.name in defect.photos for shot, _ in photos)
    return defects


def in_view(defect, shot, nearest=4.0, furthest=15.0, side=5.0):
    """Whether a photo should clearly show a defect: a little way ahead, in or beside its lane."""
    if turn(defect.heading, shot.heading) > SAME_WAY:
        return False
    angle = math.radians(shot.heading)
    east, north = defect.east - shot.east, defect.north - shot.north
    ahead = east * math.sin(angle) + north * math.cos(angle)
    right = east * math.cos(angle) - north * math.sin(angle)
    return nearest <= ahead <= furthest and abs(right) <= side


def certainty(defect):
    """How sure we are that a defect is real, from 0 to 1.

    It is the detector's own confidence, scaled by how many of the photos that should have
    shown the defect did. Two extra imaginary photos, one with it and one without, stop a
    single lucky find from counting as certain.
    """
    return defect.confidence * (len(defect.photos) + 1) / (defect.chances + 2)
