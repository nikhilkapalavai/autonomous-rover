"""Math for a robot with two driven wheels. No ROS or Webots needed."""

import math


def wheel_speeds(speed, turn, wheel_radius, wheel_separation, max_wheel_speed):
    """Convert a drive command to (left, right) wheel speeds in rad/s.

    speed is in m/s and turn is in rad/s, positive to the left. If a wheel
    would go over its limit, both are slowed equally so the path keeps its shape.
    """
    left = (speed - turn * wheel_separation / 2) / wheel_radius
    right = (speed + turn * wheel_separation / 2) / wheel_radius
    fastest = max(abs(left), abs(right))
    if fastest > max_wheel_speed:
        left *= max_wheel_speed / fastest
        right *= max_wheel_speed / fastest
    return left, right


def move_pose(x, y, heading, distance, turned):
    """Return the new (x, y, heading) after driving a short distance while turning."""
    middle = heading + turned / 2
    x += distance * math.cos(middle)
    y += distance * math.sin(middle)
    return x, y, math.remainder(heading + turned, 2 * math.pi)


def approach(value, target, step):
    """Move value toward target by at most step."""
    return value + min(max(target - value, -step), step)
