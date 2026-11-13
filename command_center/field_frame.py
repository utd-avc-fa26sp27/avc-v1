"""Converts between our field frame and the autopilot's frame (NED).

Two ways of saying where the drone is:
    FIELD frame (ours: hub, Search, camera)
        meters from the start corner; x along one wall, y along the other,
        z UP. Yaw: 0 = facing +x, counter-clockwise positive.
    NED frame (the autopilot's: ArduPilot, movement.py)
        meters from where the autopilot's position estimate started (the
        takeoff spot): north, east, DOWN. Yaw: 0 = facing north, CLOCKWISE
        positive.

Analogy: two maps of the same room with different "up" arrows and different
starting points. To convert, you need to know where the second map's start
is on the first map, and how much it's turned.

THE PLACEMENT RULE (keeps this simple): the drone takes off from the center
of the start zone, nose pointing along the field's +x wall. At takeoff, read
the autopilot's yaw once and give it to FieldFrame. That one number is all
the "calibration" there is.
"""

from __future__ import annotations

import math


def wrap_angle(angle):
    """Same angle, between -pi and pi."""
    return math.atan2(math.sin(angle), math.cos(angle))


class FieldFrame:
    """takeoff_x, takeoff_y: where the drone took off, in the field frame
    (the start zone's center, per the placement rule).
    takeoff_yaw_ned: the autopilot's yaw (radians) at takeoff, i.e. which
    compass direction the field's +x wall points."""

    def __init__(self, takeoff_x, takeoff_y, takeoff_yaw_ned):
        self.takeoff_x = takeoff_x
        self.takeoff_y = takeoff_y
        self.x_heading = takeoff_yaw_ned   # compass direction of field +x
        self.cos_heading = math.cos(takeoff_yaw_ned)
        self.sin_heading = math.sin(takeoff_yaw_ned)

    def to_ned(self, x, y, z):
        """Field (x, y, z up) -> autopilot (north, east, down)."""
        forward = x - self.takeoff_x      # along field +x
        left = y - self.takeoff_y         # along field +y (left of +x, seen from above)
        north = forward * self.cos_heading + left * self.sin_heading
        east = forward * self.sin_heading - left * self.cos_heading
        down = -z
        return north, east, down

    def to_field(self, north, east, down):
        """Autopilot (north, east, down) -> field (x, y, z up)."""
        forward = north * self.cos_heading + east * self.sin_heading
        left = north * self.sin_heading - east * self.cos_heading
        return self.takeoff_x + forward, self.takeoff_y + left, -down

    def yaw_to_field(self, yaw_ned):
        """Autopilot yaw (clockwise from north) -> field yaw (counter-clockwise from +x)."""
        return wrap_angle(self.x_heading - yaw_ned)

    def yaw_to_ned(self, yaw_field):
        """Field yaw -> autopilot yaw."""
        return wrap_angle(self.x_heading - yaw_field)
