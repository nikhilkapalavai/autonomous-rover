"""Math for a robot with two driven wheels. No ROS or Webots needed."""

import math


def wheel_speeds(forward, turn, wheel_radius, wheel_separation, max_wheel_speed):
    """Convert a drive command to (left, right) wheel speeds in rad/s.

    forward is in m/s and turn is in rad/s, positive to the left. If a wheel
    would go over its limit, both are slowed equally so the path keeps its shape.
    """
    left = (forward - turn * wheel_separation / 2) / wheel_radius
    right = (forward + turn * wheel_separation / 2) / wheel_radius
    fastest = max(abs(left), abs(right))
    if fastest > max_wheel_speed:
        left *= max_wheel_speed / fastest
        right *= max_wheel_speed / fastest
    return left, right


def move_pose(x, y, heading, left_turned, right_turned, wheel_radius, wheel_separation):
    """Return the new (x, y, heading) after each wheel turns by some radians."""
    left = left_turned * wheel_radius
    right = right_turned * wheel_radius
    distance = (left + right) / 2
    heading_change = (right - left) / wheel_separation
    middle = heading + heading_change / 2
    x += distance * math.cos(middle)
    y += distance * math.sin(middle)
    heading = math.remainder(heading + heading_change, 2 * math.pi)
    return x, y, heading
