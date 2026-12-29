"""Last check before a command reaches the motors, whoever sent it."""

import numpy as np


def limit_command(speed, turn, points, front=0.125, half_width=0.113, accel=0.5, reaction_time=0.2):
    """Return (speed, turn), with speed set to 0 if the way is blocked.

    The blocked zone is the distance needed to stop, so it grows with speed.
    Turning is still allowed, so the rover can find another way.
    """
    points = np.asarray(points, dtype=float).reshape(-1, 2)
    if speed == 0 or len(points) == 0:
        return speed, turn
    ahead = points[:, 0] * np.sign(speed)
    zone = front + abs(speed) * reaction_time + speed**2 / (2 * accel) + 0.01
    blocked = (ahead > 0) & (ahead < zone) & (np.abs(points[:, 1]) < half_width)
    return (0.0 if blocked.any() else speed), turn
