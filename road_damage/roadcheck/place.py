"""Works out where on the ground a defect is, from its box in a photo and the photo's GPS."""
import math
from dataclasses import dataclass

EARTH = 6371000.0
SLOPE = 3.0         # degrees a road may rise above the horizon before a find cannot be on it


@dataclass(frozen=True)
class Camera:
    """A camera behind a windscreen. Its height is an assumption. roadcheck.aim measures the rest."""
    width: int
    height: int
    view: float = 66.6            # degrees, left to right
    above_road: float = 1.3       # metres
    tilt: float = 0.0             # degrees, positive when it points down
    turn: float = 0.0             # degrees, positive when it points right of the way it is moving

    @property
    def focal(self):
        return self.width / 2 / math.tan(math.radians(self.view / 2))

    @property
    def horizon(self):
        return self.height / 2 - self.focal * math.tan(math.radians(self.tilt))

    @property
    def straight_ahead(self):
        return self.width / 2 - self.focal * math.tan(math.radians(self.turn))


@dataclass(frozen=True)
class Shot:
    """Where and which way a photo was taken. Position in metres, heading clockwise from north."""
    name: str
    trip: str
    road: str
    east: float
    north: float
    heading: float


def to_metres(lat, lng, origin):
    return (EARTH * math.radians(lng - origin[1]) * math.cos(math.radians(origin[0])),
            EARTH * math.radians(lat - origin[0]))


def to_degrees(east, north, origin):
    return (origin[0] + math.degrees(north / EARTH),
            origin[1] + math.degrees(east / EARTH / math.cos(math.radians(origin[0]))))


def distance_ahead(row, camera):
    """Metres from the camera to the point on a flat road seen in this row of the photo."""
    below = row - camera.horizon
    return math.inf if below <= 0 else camera.focal * camera.above_road / below


def on_ground(box, camera):
    """Return (metres ahead, metres to the right, rough area in square metres) for a box.

    The near edge of the box is used, because a small error in the camera's tilt matters
    much less close to the car. The result is None for a find that cannot be on the road, such
    as a tree against the sky.
    """
    near = distance_ahead(box.bottom, camera)
    if math.isinf(near) or box.top < camera.horizon - camera.focal * math.tan(math.radians(SLOPE)):
        return None
    far = min(distance_ahead(box.top, camera), near + 10)
    middle = (box.left + box.right) / 2 - camera.straight_ahead
    width = (box.right - box.left) * near / camera.focal
    return near, middle * near / camera.focal, width * (far - near)


def on_map(ahead, right, shot):
    """Turn metres ahead and to the right of the car into metres east and north."""
    angle = math.radians(shot.heading)
    return (shot.east + ahead * math.sin(angle) + right * math.cos(angle),
            shot.north + ahead * math.cos(angle) - right * math.sin(angle))


def while_moving(shots, least=3.0):
    """Drop photos taken while the car stood still.

    They show the same spot again, and the recorded heading comes from the car's movement.
    """
    kept = []
    for shot in shots:
        last = kept[-1] if kept and kept[-1].trip == shot.trip else None
        if last is None or math.hypot(shot.east - last.east, shot.north - last.north) >= least:
            kept.append(shot)
    return kept
