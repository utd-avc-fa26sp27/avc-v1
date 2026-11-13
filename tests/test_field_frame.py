"""Field frame <-> autopilot (NED) frame."""

import math

import pytest

from command_center.field_frame import FieldFrame

HOME = (0.762, 0.762)


def test_takeoff_spot_is_the_autopilots_zero():
    frame = FieldFrame(HOME[0], HOME[1], 0.3)
    assert frame.to_ned(HOME[0], HOME[1], 0.0) == pytest.approx((0.0, 0.0, 0.0))


def test_up_in_the_field_is_negative_down():
    frame = FieldFrame(HOME[0], HOME[1], 0.0)
    north, east, down = frame.to_ned(HOME[0], HOME[1], 1.3)
    assert down == pytest.approx(-1.3)


def test_plus_x_wall_facing_north():
    """+x is north; +y (left of +x, seen from above) is west."""
    frame = FieldFrame(0.0, 0.0, 0.0)
    assert frame.to_ned(1.0, 0.0, 0.0) == pytest.approx((1.0, 0.0, 0.0))
    assert frame.to_ned(0.0, 1.0, 0.0) == pytest.approx((0.0, -1.0, 0.0))


def test_plus_x_wall_facing_east():
    """+x is east; +y (left of east) is north."""
    frame = FieldFrame(0.0, 0.0, math.pi / 2)
    assert frame.to_ned(1.0, 0.0, 0.0) == pytest.approx((0.0, 1.0, 0.0))
    assert frame.to_ned(0.0, 1.0, 0.0) == pytest.approx((1.0, 0.0, 0.0))


@pytest.mark.parametrize("heading_deg", [0, 37, 90, 180, -90, 271])
def test_round_trip_any_heading(heading_deg):
    frame = FieldFrame(HOME[0], HOME[1], math.radians(heading_deg))
    for point in [(5.0, 3.0, 1.3), (0.0, 13.7, 0.0), (12.1, 0.4, 2.0)]:
        north, east, down = frame.to_ned(*point)
        assert frame.to_field(north, east, down) == pytest.approx(point)


@pytest.mark.parametrize("heading_deg", [0, 37, 90, 180, -90])
def test_distances_are_kept(heading_deg):
    """Converting turns and shifts the map; it never stretches it."""
    frame = FieldFrame(HOME[0], HOME[1], math.radians(heading_deg))
    a = frame.to_ned(2.0, 3.0, 1.0)
    b = frame.to_ned(7.0, 9.0, 1.0)
    assert math.dist(a, b) == pytest.approx(math.dist((2.0, 3.0), (7.0, 9.0)))


def test_yaw_at_takeoff_is_field_yaw_zero():
    frame = FieldFrame(HOME[0], HOME[1], math.radians(37))
    assert frame.yaw_to_field(math.radians(37)) == pytest.approx(0.0)


def test_turning_left_is_positive_in_the_field_and_negative_in_ned():
    frame = FieldFrame(0.0, 0.0, 0.0)            # +x faces north
    # facing west (NED yaw -90 deg) = facing +y = field yaw +90 deg
    assert frame.yaw_to_field(math.radians(-90)) == pytest.approx(math.pi / 2)
    assert frame.yaw_to_ned(math.pi / 2) == pytest.approx(math.radians(-90))


def test_yaw_round_trip():
    frame = FieldFrame(0.0, 0.0, math.radians(200))
    for yaw in (0.0, 1.0, -2.5, 3.0):
        assert frame.yaw_to_field(frame.yaw_to_ned(yaw)) == pytest.approx(yaw)
