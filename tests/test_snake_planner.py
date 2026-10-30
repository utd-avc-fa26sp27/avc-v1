"""Tests for search/snake_planner.py.

Two kinds of tests live here:

  BEHAVIOR tests  check one rule from the contract at a time
                  ("3 sightings confirm a cube", "stale pose -> HOLD").

  OUTCOME tests   fly a simulated drone along the whole route and check the
                  mission goal with geometry that doesn't reuse the planner's
                  own math ("every spot of the field was seen",
                  "the flight path never enters an avoid zone").

Run from the repo root:  python -m pytest -v
"""

import dataclasses
import math
import random
import time

import pytest

from command_center.types import CubeColor, Detection, Pose, SearchStatus
from search.snake_planner import (
    AVOID_CLEARANCE,
    SAFETY_BUFFER,
    WAYPOINT_REACHED_RADIUS,
    SnakePlanner,
)

# A realistic setup: 15-yard field, 2 m between legs, 1 m from the walls.
FIELD_SIZE = 13.716
ALTITUDE = 1.3
SPACING = 2.0
MARGIN = 1.0


# ----------------------------------------------------------------------
# Helpers
# ----------------------------------------------------------------------


def make_planner(spacing=SPACING):
    return SnakePlanner(FIELD_SIZE, FIELD_SIZE, ALTITUDE, spacing, MARGIN)


def good_pose(x, y, now):
    """A valid, fresh pose at (x, y)."""
    return Pose(x, y, ALTITUDE, 0.0, True, now)


def sighting(color, x, y, now, confidence=0.9):
    return Detection(color, x, y, 0.08, confidence, now)


def fly_whole_route(planner, max_steps=1000):
    """Simulated drone: teleport to each waypoint the planner gives.

    Returns (flight_path, last_result). flight_path is the list of (x, y)
    points visited, starting at the origin, in order.
    """
    x = 0.0
    y = 0.0
    now = 0.0
    flight_path = [(x, y)]
    result = None
    for step in range(max_steps):
        result = planner.update(good_pose(x, y, now), [], now)
        if result.status != SearchStatus.SEARCHING:
            return flight_path, result
        x = result.waypoint[0]
        y = result.waypoint[1]
        flight_path.append((x, y))
        now = now + 0.1
    raise AssertionError("route never finished")


def distance_point_to_segment(px, py, ax, ay, bx, by):
    """Shortest floor distance from point P to the line segment A-B."""
    segment_dx = bx - ax
    segment_dy = by - ay
    length_squared = segment_dx * segment_dx + segment_dy * segment_dy
    if length_squared == 0:
        return math.hypot(px - ax, py - ay)
    # How far along A->B the closest point sits, clamped to the segment.
    t = ((px - ax) * segment_dx + (py - ay) * segment_dy) / length_squared
    t = max(0.0, min(1.0, t))
    closest_x = ax + t * segment_dx
    closest_y = ay + t * segment_dy
    return math.hypot(px - closest_x, py - closest_y)


def segment_enters_rectangle(ax, ay, bx, by, rectangle, samples=200):
    """True if the straight flight from A to B passes inside the rectangle.

    Checks many points along the segment. Simple and obviously correct,
    which matters more here than speed.
    """
    x_low, y_low, x_high, y_high = rectangle
    for i in range(samples + 1):
        t = i / samples
        x = ax + t * (bx - ax)
        y = ay + t * (by - ay)
        if x_low < x < x_high and y_low < y < y_high:
            return True
    return False


def uncovered_spots(flight_path, camera_half_width, area, grid_step=0.25):
    """Grid points in `area` farther than camera_half_width from the flight path.

    Models the camera as seeing a strip camera_half_width wide on each side
    of wherever the drone flew. Empty list = full coverage.
    """
    x_low, y_low, x_high, y_high = area
    missed = []
    x = x_low
    while x <= x_high + 1e-9:
        y = y_low
        while y <= y_high + 1e-9:
            closest = float("inf")
            for i in range(len(flight_path) - 1):
                ax, ay = flight_path[i]
                bx, by = flight_path[i + 1]
                closest = min(closest, distance_point_to_segment(x, y, ax, ay, bx, by))
            if closest > camera_half_width + 1e-6:
                missed.append((round(x, 2), round(y, 2)))
            y = y + grid_step
        x = x + grid_step
    return missed


# ----------------------------------------------------------------------
# Setup checks
# ----------------------------------------------------------------------


def test_rejects_zero_spacing():
    with pytest.raises(ValueError):
        SnakePlanner(FIELD_SIZE, FIELD_SIZE, ALTITUDE, 0.0, MARGIN)


def test_rejects_margin_bigger_than_field():
    with pytest.raises(ValueError):
        SnakePlanner(FIELD_SIZE, FIELD_SIZE, ALTITUDE, SPACING, 7.0)


# ----------------------------------------------------------------------
# Rule 1: snake shape
# ----------------------------------------------------------------------


def test_first_waypoint_is_corner_nearest_start_zone():
    planner = make_planner()
    result = planner.update(good_pose(0.0, 0.0, 0.0), [], 0.0)
    assert result.status == SearchStatus.SEARCHING
    assert result.waypoint == (MARGIN, MARGIN, ALTITUDE)


def test_legs_alternate_direction_and_step_by_spacing():
    flight_path, result = fly_whole_route(make_planner())
    # Path after the origin: leg start, leg end, next leg start, next leg end...
    leg_points = flight_path[1:]
    for leg_number in range(len(leg_points) // 2):
        leg_start = leg_points[2 * leg_number]
        leg_end = leg_points[2 * leg_number + 1]
        assert leg_start[1] == pytest.approx(leg_end[1])  # leg runs along x
        if leg_number % 2 == 0:
            assert leg_end[0] > leg_start[0]               # even legs fly +x
        else:
            assert leg_end[0] < leg_start[0]               # odd legs fly -x

    leg_y_values = []
    for i in range(0, len(leg_points), 2):
        leg_y_values.append(leg_points[i][1])
    for i in range(len(leg_y_values) - 1):
        gap = leg_y_values[i + 1] - leg_y_values[i]
        assert 0 < gap <= SPACING + 1e-9


def test_waypoint_advances_only_when_within_radius():
    planner = make_planner()
    first = planner.update(good_pose(0.0, 0.0, 0.0), [], 0.0).waypoint

    # 0.5 m away: not reached, same waypoint again.
    near_miss = planner.update(good_pose(first[0] + 0.5, first[1], 0.1), [], 0.1)
    assert near_miss.waypoint == first

    # 0.2 m away: reached, planner moves on.
    reached = planner.update(good_pose(first[0] + 0.2, first[1], 0.2), [], 0.2)
    assert reached.waypoint != first


def test_full_route_ends_in_coverage_complete():
    flight_path, result = fly_whole_route(make_planner())
    assert result.status == SearchStatus.COVERAGE_COMPLETE
    assert result.progress == 1.0
    assert result.waypoint is None


# ----------------------------------------------------------------------
# OUTCOME: does the snake actually see the whole field?
# ----------------------------------------------------------------------


def test_outcome_every_spot_in_flyable_area_is_seen():
    """With legs SPACING apart, a camera seeing SPACING/2 to each side
    should leave no gaps anywhere inside the margin."""
    flight_path, result = fly_whole_route(make_planner())
    flyable_area = (MARGIN, MARGIN, FIELD_SIZE - MARGIN, FIELD_SIZE - MARGIN)
    missed = uncovered_spots(flight_path, SPACING / 2, flyable_area)
    assert missed == []


def test_outcome_coverage_holds_when_spacing_does_not_divide_evenly():
    """1.7 m spacing doesn't fit the field evenly. The extra last leg must
    still close the gap along the far edge."""
    flight_path, result = fly_whole_route(make_planner(spacing=1.7))
    flyable_area = (MARGIN, MARGIN, FIELD_SIZE - MARGIN, FIELD_SIZE - MARGIN)
    assert uncovered_spots(flight_path, 1.7 / 2, flyable_area) == []


# ----------------------------------------------------------------------
# Rule 2: stay in bounds, stay out of avoid zones
# ----------------------------------------------------------------------


def test_every_waypoint_inside_field_minus_margin():
    flight_path, result = fly_whole_route(make_planner())
    for x, y in flight_path[1:]:
        assert MARGIN - 1e-9 <= x <= FIELD_SIZE - MARGIN + 1e-9
        assert MARGIN - 1e-9 <= y <= FIELD_SIZE - MARGIN + 1e-9


def test_outcome_flight_path_never_enters_avoid_zone_in_middle_of_leg():
    zone = (5.0, 4.0, 8.0, 6.0)
    planner = make_planner()
    planner.set_avoid([zone])
    flight_path, result = fly_whole_route(planner)

    for i in range(len(flight_path) - 1):
        ax, ay = flight_path[i]
        bx, by = flight_path[i + 1]
        assert not segment_enters_rectangle(ax, ay, bx, by, zone), (
            "segment " + str(flight_path[i]) + " -> " + str(flight_path[i + 1])
        )
    assert result.status == SearchStatus.COVERAGE_COMPLETE


def test_avoid_zone_corners_accepted_in_any_order():
    planner_a = make_planner()
    planner_b = make_planner()
    planner_a.set_avoid([(5.0, 4.0, 8.0, 6.0)])
    planner_b.set_avoid([(8.0, 6.0, 5.0, 4.0)])
    assert planner_a.waypoints == planner_b.waypoints


# Zones placed where a straight step-over between two legs would cross them.
STEP_OVER_ZONES = [
    # Left wall, between leg 1 (y=3) and leg 2 (y=5).
    (0.0, 3.5, 2.0, 4.5),
    # Right wall, between leg 0 (y=1) and leg 1 (y=3).
    (11.7, 1.5, FIELD_SIZE, 2.5),
]


@pytest.mark.parametrize("zone", STEP_OVER_ZONES)
def test_outcome_step_over_never_crosses_avoid_zone(zone):
    planner = make_planner()
    planner.set_avoid([zone])
    flight_path, result = fly_whole_route(planner)
    for i in range(len(flight_path) - 1):
        ax, ay = flight_path[i]
        bx, by = flight_path[i + 1]
        assert not segment_enters_rectangle(ax, ay, bx, by, zone), (
            "segment " + str(flight_path[i]) + " -> " + str(flight_path[i + 1])
        )
    assert result.status == SearchStatus.COVERAGE_COMPLETE


@pytest.mark.parametrize("zone", STEP_OVER_ZONES)
def test_outcome_side_step_still_covers_field_outside_zone(zone):
    """Side-stepping must not open a coverage gap anywhere the drone is allowed
    to look. Spots inside the zone (plus clearance) are excused."""
    planner = make_planner()
    planner.set_avoid([zone])
    flight_path, result = fly_whole_route(planner)
    flyable_area = (MARGIN, MARGIN, FIELD_SIZE - MARGIN, FIELD_SIZE - MARGIN)

    clearance = AVOID_CLEARANCE
    x_low, y_low, x_high, y_high = zone
    real_gaps = []
    for x, y in uncovered_spots(flight_path, SPACING / 2, flyable_area):
        inside_padded_zone = (
            x_low - clearance <= x <= x_high + clearance
            and y_low - clearance <= y <= y_high + clearance
        )
        if not inside_padded_zone:
            real_gaps.append((x, y))
    assert real_gaps == []


# Zones that touch a wall or sit in a corner (review Bug 1).
WALL_ZONES = [
    (0.0, 4.5, 2.5, 5.5),                        # left wall, covers a leg start
    (11.5, 6.5, FIELD_SIZE, 7.5),                # right wall, covers a leg end
    (5.0, 0.0, 7.0, 1.5),                        # bottom wall
    (5.0, 12.5, 7.0, FIELD_SIZE),                # top wall
    (0.0, 0.0, 2.0, 2.0),                        # bottom-left corner (start corner)
    (11.7, 11.7, FIELD_SIZE, FIELD_SIZE),        # top-right corner
]


def point_inside_zone(x, y, zone):
    x_low, y_low, x_high, y_high = zone
    return x_low < x < x_high and y_low < y < y_high


@pytest.mark.parametrize("zone", WALL_ZONES)
def test_no_waypoint_inside_wall_zone(zone):
    planner = make_planner()
    planner.set_avoid([zone])
    for leg_number, waypoint in planner.waypoints:
        assert not point_inside_zone(waypoint[0], waypoint[1], zone), str(waypoint)


@pytest.mark.parametrize("zone", WALL_ZONES)
def test_outcome_flight_path_never_enters_wall_zone(zone):
    planner = make_planner()
    planner.set_avoid([zone])
    flight_path, result = fly_whole_route(planner)

    # Start at index 1: the takeoff hop from the origin isn't planned by Search.
    # (A zone over the start corner means the drone takes off inside it, which
    # is a hub/rules question, not a route question.)
    for i in range(1, len(flight_path) - 1):
        ax, ay = flight_path[i]
        bx, by = flight_path[i + 1]
        assert not segment_enters_rectangle(ax, ay, bx, by, zone), (
            "segment " + str(flight_path[i]) + " -> " + str(flight_path[i + 1])
        )
    assert result.status == SearchStatus.COVERAGE_COMPLETE


@pytest.mark.parametrize("zone", WALL_ZONES)
def test_outcome_wall_zone_leaves_no_gap_outside_zone(zone):
    planner = make_planner()
    planner.set_avoid([zone])
    flight_path, result = fly_whole_route(planner)
    flyable_area = (MARGIN, MARGIN, FIELD_SIZE - MARGIN, FIELD_SIZE - MARGIN)

    clearance = AVOID_CLEARANCE
    x_low, y_low, x_high, y_high = zone
    real_gaps = []
    for x, y in uncovered_spots(flight_path, SPACING / 2, flyable_area):
        inside_padded_zone = (
            x_low - clearance <= x <= x_high + clearance
            and y_low - clearance <= y <= y_high + clearance
        )
        if not inside_padded_zone:
            real_gaps.append((x, y))
    assert real_gaps == []


# ----------------------------------------------------------------------
# Review Bug 2: zones that cut the field apart
# ----------------------------------------------------------------------


def assert_path_avoids_zones(flight_path, zones):
    """No segment of the flight (after the takeoff hop) enters any zone."""
    for i in range(1, len(flight_path) - 1):
        ax, ay = flight_path[i]
        bx, by = flight_path[i + 1]
        for zone in zones:
            assert not segment_enters_rectangle(ax, ay, bx, by, zone), (
                "segment " + str(flight_path[i]) + " -> " + str(flight_path[i + 1])
                + " enters " + str(zone)
            )


def first_update_event_names(planner):
    result = planner.update(good_pose(0.0, 0.0, 0.0), [], 0.0)
    return event_names(result)


def test_wall_to_wall_zone_sweeps_near_side_without_crossing():
    zone = (6.0, 0.0, 7.0, 13.7)  # the reviewers' case
    planner = make_planner()
    planner.set_avoid([zone])
    flight_path, result = fly_whole_route(planner)

    assert_path_avoids_zones(flight_path, [zone])
    assert result.status == SearchStatus.COVERAGE_COMPLETE
    for x, y in flight_path:
        assert x <= 6.0  # never reaches the far side

    # The near side is fully covered.
    near_side = (MARGIN, MARGIN, 6.0 - AVOID_CLEARANCE, FIELD_SIZE - MARGIN)
    assert uncovered_spots(flight_path, SPACING / 2, near_side) == []


def test_wall_to_wall_zone_reports_coverage_limited():
    planner = make_planner()
    planner.set_avoid([(6.0, 0.0, 7.0, 13.7)])
    assert planner.coverage_limited
    assert "COVERAGE_LIMITED" in first_update_event_names(planner)


def test_full_width_zone_sweeps_bottom_half_without_crossing():
    zone = (0.0, 6.0, FIELD_SIZE, 7.0)
    planner = make_planner()
    planner.set_avoid([zone])
    flight_path, result = fly_whole_route(planner)

    assert_path_avoids_zones(flight_path, [zone])
    assert result.status == SearchStatus.COVERAGE_COMPLETE
    assert planner.coverage_limited
    for x, y in flight_path:
        assert y <= 6.0


def test_two_stacked_zones_act_as_one_wall():
    zones = [(6.0, 0.0, 7.0, 7.0), (6.0, 6.5, 7.0, FIELD_SIZE)]
    planner = make_planner()
    planner.set_avoid(zones)
    flight_path, result = fly_whole_route(planner)

    assert_path_avoids_zones(flight_path, zones)
    assert result.status == SearchStatus.COVERAGE_COMPLETE
    assert planner.coverage_limited
    near_side = (MARGIN, MARGIN, 6.0 - AVOID_CLEARANCE, FIELD_SIZE - MARGIN)
    assert uncovered_spots(flight_path, SPACING / 2, near_side) == []


def test_zones_with_a_gap_between_them_are_not_a_wall():
    # Offset zones leave a passage, so the whole field stays reachable.
    planner = make_planner()
    planner.set_avoid([(2.0, 0.0, 4.0, 7.0), (8.0, 6.5, 10.0, FIELD_SIZE)])
    assert not planner.coverage_limited


def test_open_field_never_reports_coverage_limited():
    planner = make_planner()
    assert not planner.coverage_limited
    assert "COVERAGE_LIMITED" not in first_update_event_names(planner)


def test_randomized_zones_never_crossed():
    """Hundreds of random zone layouts (seeded, so every run is identical).

    Checks the two promises that matter most, whatever the layout:
    the drone never enters a zone, and the route always finishes.
    """
    import random

    generator = random.Random(4485)
    for case_number in range(150):
        zones = []
        for zone_number in range(generator.randint(1, 3)):
            width = generator.uniform(0.5, 6.0)
            height = generator.uniform(0.5, 6.0)
            x_low = generator.uniform(0.0, FIELD_SIZE - width)
            y_low = generator.uniform(0.0, FIELD_SIZE - height)
            zones.append((x_low, y_low, x_low + width, y_low + height))

        planner = make_planner()
        planner.set_avoid(zones)
        for leg_number, waypoint in planner.waypoints:
            for zone in zones:
                assert not point_inside_zone(waypoint[0], waypoint[1], zone), (
                    "case " + str(case_number) + ": waypoint " + str(waypoint)
                    + " inside " + str(zone)
                )

        flight_path, result = fly_whole_route(planner)
        assert result.status == SearchStatus.COVERAGE_COMPLETE, "case " + str(case_number)
        assert_path_avoids_zones(flight_path, zones)


def test_set_avoid_mid_flight_restarts_current_leg():
    planner = make_planner()
    planner.update(good_pose(0.0, 0.0, 0.0), [], 0.0)
    planner.update(good_pose(MARGIN, MARGIN, 0.1), [], 0.1)  # reach leg 0 start
    planner.set_avoid([(5.0, 8.0, 6.0, 9.0)])                 # far from leg 0
    result = planner.update(good_pose(3.0, MARGIN, 0.2), [], 0.2)
    assert result.waypoint == (MARGIN, MARGIN, ALTITUDE)      # back to leg 0 start


# ----------------------------------------------------------------------
# HOLD: bad or stale pose
# ----------------------------------------------------------------------


def test_invalid_pose_returns_hold():
    planner = make_planner()
    bad_pose = Pose(1.0, 1.0, ALTITUDE, 0.0, False, 0.0)
    result = planner.update(bad_pose, [], 0.0)
    assert result.status == SearchStatus.HOLD
    assert result.waypoint is None


def test_stale_pose_returns_hold():
    planner = make_planner()
    result = planner.update(good_pose(1.0, 1.0, 0.0), [], 0.6)  # pose 0.6 s old
    assert result.status == SearchStatus.HOLD


def test_pose_exactly_half_second_old_is_still_usable():
    planner = make_planner()
    result = planner.update(good_pose(1.0, 1.0, 0.0), [], 0.5)
    assert result.status == SearchStatus.SEARCHING


# ----------------------------------------------------------------------
# Rule 3: confirm before claiming
# ----------------------------------------------------------------------


def as_new_frame(detections, now):
    """The same sightings, stamped as a NEW camera frame taken at `now`."""
    fresh = []
    for detection in detections:
        fresh.append(dataclasses.replace(detection, timestamp=now))
    return fresh


def feed_sightings(planner, sightings_per_update):
    """Call update once per entry; each entry is the detection list for that cycle.

    Each cycle is a new camera frame (its timestamp is the cycle time), like a
    real camera. Re-sending one old frame is tested separately.
    """
    result = None
    now = 0.0
    for detections in sightings_per_update:
        frame = as_new_frame(detections, now)
        result = planner.update(good_pose(MARGIN, MARGIN, now), frame, now)
        now = now + 0.1
    return result


def test_target_confirmed_after_three_consecutive_sightings():
    planner = make_planner()
    planner.set_target(CubeColor.YELLOW)
    yellow = sighting(CubeColor.YELLOW, 6.4, 2.0, 0.0)

    after_two = feed_sightings(planner, [[yellow], [yellow]])
    assert after_two.status == SearchStatus.SEARCHING

    third_frame = as_new_frame([yellow], 0.2)
    after_three = planner.update(good_pose(MARGIN, MARGIN, 0.2), third_frame, 0.2)
    assert after_three.status == SearchStatus.TARGET_LOCATED
    assert after_three.target_pos == pytest.approx((6.4, 2.0, 0.08))


def test_missing_one_update_restarts_the_streak():
    planner = make_planner()
    planner.set_target(CubeColor.YELLOW)
    yellow = sighting(CubeColor.YELLOW, 6.4, 2.0, 0.0)
    result = feed_sightings(planner, [[yellow], [yellow], [], [yellow], [yellow]])
    assert result.status == SearchStatus.SEARCHING


def test_sighting_that_jumps_more_than_radius_restarts_the_streak():
    planner = make_planner()
    planner.set_target(CubeColor.YELLOW)
    here = sighting(CubeColor.YELLOW, 6.4, 2.0, 0.0)
    far = sighting(CubeColor.YELLOW, 7.0, 2.0, 0.0)  # 0.6 m away
    result = feed_sightings(planner, [[here], [here], [far]])
    assert result.status == SearchStatus.SEARCHING


def test_low_confidence_sightings_are_ignored():
    planner = make_planner()
    planner.set_target(CubeColor.YELLOW)
    blurry = sighting(CubeColor.YELLOW, 6.4, 2.0, 0.0, confidence=0.5)
    result = feed_sightings(planner, [[blurry], [blurry], [blurry]])
    assert result.status == SearchStatus.SEARCHING


def test_wrong_color_does_not_locate_target():
    planner = make_planner()
    planner.set_target(CubeColor.RED)
    yellow = sighting(CubeColor.YELLOW, 6.4, 2.0, 0.0)
    result = feed_sightings(planner, [[yellow], [yellow], [yellow]])
    assert result.status == SearchStatus.SEARCHING


# ----------------------------------------------------------------------
# Rule 4: remember every cube seen
# ----------------------------------------------------------------------


def test_target_set_after_cube_already_seen_is_located_next_update():
    planner = make_planner()
    yellow = sighting(CubeColor.YELLOW, 6.4, 2.0, 0.0)
    feed_sightings(planner, [[yellow], [yellow], [yellow]])  # no target yet

    planner.set_target(CubeColor.YELLOW)
    result = planner.update(good_pose(MARGIN, MARGIN, 1.0), [], 1.0)
    assert result.status == SearchStatus.TARGET_LOCATED
    assert result.target_pos == pytest.approx((6.4, 2.0, 0.08))


def test_clearing_target_keeps_searching():
    planner = make_planner()
    yellow = sighting(CubeColor.YELLOW, 6.4, 2.0, 0.0)
    planner.set_target(CubeColor.YELLOW)
    feed_sightings(planner, [[yellow], [yellow], [yellow]])

    planner.set_target(None)
    result = planner.update(good_pose(MARGIN, MARGIN, 1.0), [], 1.0)
    assert result.status == SearchStatus.SEARCHING


# ----------------------------------------------------------------------
# Rule 5: deterministic
# ----------------------------------------------------------------------


def test_same_calls_give_same_results():
    def run_scripted_mission():
        planner = make_planner()
        planner.set_avoid([(5.0, 4.0, 8.0, 6.0)])
        planner.set_target(CubeColor.BLUE)
        outputs = []
        x = 0.0
        y = 0.0
        for step in range(40):
            now = step * 0.1
            detections = []
            if step > 30:
                detections = [sighting(CubeColor.BLUE, 3.0, 9.0, now)]
            result = planner.update(good_pose(x, y, now), detections, now)
            outputs.append(result)
            if result.waypoint is not None:
                x = result.waypoint[0]
                y = result.waypoint[1]
        return outputs

    assert run_scripted_mission() == run_scripted_mission()


# ----------------------------------------------------------------------
# Rule 6: events for the Appendix B log
# ----------------------------------------------------------------------


def event_names(result):
    names = []
    for event in result.events:
        names.append(event.name)
    return names


def test_search_started_only_on_first_update():
    planner = make_planner()
    first = planner.update(good_pose(0.0, 0.0, 0.0), [], 0.0)
    second = planner.update(good_pose(0.0, 0.0, 0.1), [], 0.1)
    assert event_names(first) == ["SEARCH_STARTED"]
    assert event_names(second) == []


def test_full_event_sequence_for_a_found_target():
    planner = make_planner()
    planner.set_target(CubeColor.YELLOW)
    yellow = sighting(CubeColor.YELLOW, 6.4, 2.0, 0.0)

    all_names = []
    now = 0.0
    for step in range(5):
        frame = as_new_frame([yellow], now)
        result = planner.update(good_pose(MARGIN, MARGIN, now), frame, now)
        all_names = all_names + event_names(result)
        now = now + 0.1

    # TARGET_LOCATED is logged once even though the status repeats.
    assert all_names == ["SEARCH_STARTED", "TARGET_CHANGED", "CUBE_SEEN", "TARGET_LOCATED"]


def test_event_elapsed_time_counts_from_search_start():
    planner = make_planner()
    planner.update(good_pose(0.0, 0.0, 10.0), [], 10.0)
    yellow = sighting(CubeColor.YELLOW, 6.4, 2.0, 10.0)
    result = None
    for now in [10.1, 10.2, 10.3]:
        frame = as_new_frame([yellow], now)
        result = planner.update(good_pose(0.0, 0.0, now), frame, now)
    cube_seen = result.events[0]
    assert cube_seen.name == "CUBE_SEEN"
    assert cube_seen.elapsed == pytest.approx(0.3)


# ----------------------------------------------------------------------
# Timing: must finish well under 20 ms per update
# ----------------------------------------------------------------------


def test_update_is_fast_enough():
    planner = make_planner(spacing=0.5)  # many legs = worst case
    planner.set_avoid([(2.0, 2.0, 4.0, 4.0), (8.0, 8.0, 10.0, 10.0)])
    detections = []
    for color in CubeColor:
        detections.append(sighting(color, 5.0, 5.0, 0.0))

    slowest = 0.0
    for step in range(500):
        now = step * 0.1
        start = time.perf_counter()
        planner.update(good_pose(1.0, 1.0, now), detections, now)
        slowest = max(slowest, time.perf_counter() - start)
    assert slowest < 0.020



# ======================================================================
# Input checks: bad data from other modules must never break the rules.
# Each test below failed before the fix and passes after.
# ======================================================================

NAN = float("nan")
INFINITY = float("inf")


# ----------------------------------------------------------------------
# Bad settings are rejected before takeoff
# ----------------------------------------------------------------------


def build_planner(field_width=FIELD_SIZE, field_length=FIELD_SIZE,
                  altitude=ALTITUDE, spacing=SPACING, margin=MARGIN):
    return SnakePlanner(field_width, field_length, altitude, spacing, margin)


BAD_SETTINGS = [
    {"margin": -1.0},          # waypoints would be outside the field
    {"altitude": 0.0},
    {"altitude": -1.3},
    {"field_width": 0.0},
    {"field_length": -5.0},
    {"altitude": NAN},
    {"spacing": INFINITY},
    {"field_width": None},
    {"spacing": "2.0"},        # text, not a number
    {"spacing": True},         # True counts as 1 in Python; reject it anyway
]


@pytest.mark.parametrize("changes", BAD_SETTINGS)
def test_rejects_bad_settings(changes):
    with pytest.raises(ValueError):
        build_planner(**changes)


def test_zero_margin_is_allowed():
    planner = build_planner(margin=0.0)
    first_leg, first_waypoint = planner.waypoints[0]
    assert first_waypoint[0] == 0.0 and first_waypoint[1] == 0.0


# ----------------------------------------------------------------------
# One camera frame can only count once (Rule 3)
# ----------------------------------------------------------------------


def test_one_camera_frame_resent_three_times_does_not_confirm():
    planner = make_planner()
    planner.set_target(CubeColor.BLUE)
    one_frame = sighting(CubeColor.BLUE, 4.0, 4.0, 0.0)  # taken at t = 0.0

    result = None
    for now in [0.0, 0.1, 0.2]:
        result = planner.update(good_pose(MARGIN, MARGIN, now), [one_frame], now)
    assert result.status == SearchStatus.SEARCHING


def test_resent_frame_neither_counts_nor_breaks_the_streak():
    """Camera slower than the hub: frame 0 arrives twice, then frames 1 and 2.
    That's 3 real frames, so the cube is confirmed on the 4th cycle."""
    planner = make_planner()
    planner.set_target(CubeColor.BLUE)
    frame_0 = sighting(CubeColor.BLUE, 4.0, 4.0, 0.0)
    frame_1 = sighting(CubeColor.BLUE, 4.0, 4.0, 0.2)
    frame_2 = sighting(CubeColor.BLUE, 4.0, 4.0, 0.3)

    planner.update(good_pose(MARGIN, MARGIN, 0.0), [frame_0], 0.0)
    planner.update(good_pose(MARGIN, MARGIN, 0.1), [frame_0], 0.1)  # repeat
    planner.update(good_pose(MARGIN, MARGIN, 0.2), [frame_1], 0.2)
    result = planner.update(good_pose(MARGIN, MARGIN, 0.3), [frame_2], 0.3)
    assert result.status == SearchStatus.TARGET_LOCATED


# ----------------------------------------------------------------------
# Old, future-dated, and non-number detections are ignored
# ----------------------------------------------------------------------


def three_cycles_of(make_detection):
    """Run 3 cycles; each cycle's detection comes from make_detection(now)."""
    planner = make_planner()
    planner.set_target(CubeColor.RED)
    result = None
    all_names = []
    for now in [1.0, 1.1, 1.2]:
        result = planner.update(good_pose(MARGIN, MARGIN, now), [make_detection(now)], now)
        all_names = all_names + event_names(result)
    return result, all_names


def test_old_detections_are_ignored():
    def old(now):
        return sighting(CubeColor.RED, 5.0, 5.0, now - 0.6)  # 0.6 s old
    result, names = three_cycles_of(old)
    assert result.status == SearchStatus.SEARCHING


def test_detections_from_the_future_are_ignored():
    def future(now):
        return sighting(CubeColor.RED, 5.0, 5.0, now + 1.0)
    result, names = three_cycles_of(future)
    assert result.status == SearchStatus.SEARCHING


@pytest.mark.parametrize("field_name", ["x", "y", "z", "confidence", "timestamp"])
@pytest.mark.parametrize("bad_value", [NAN, INFINITY])
def test_non_number_detection_is_ignored(field_name, bad_value):
    def broken(now):
        good = sighting(CubeColor.RED, 5.0, 5.0, now)
        return dataclasses.replace(good, **{field_name: bad_value})
    result, names = three_cycles_of(broken)
    assert result.status == SearchStatus.SEARCHING
    assert "CUBE_SEEN" not in names


def test_confidence_above_one_is_ignored():
    def impossible(now):
        return sighting(CubeColor.RED, 5.0, 5.0, now, confidence=1.5)
    result, names = three_cycles_of(impossible)
    assert result.status == SearchStatus.SEARCHING


def test_good_detections_still_confirm():
    """Control case for the tests above: fresh, normal sightings do confirm."""
    def fresh(now):
        return sighting(CubeColor.RED, 5.0, 5.0, now)
    result, names = three_cycles_of(fresh)
    assert result.status == SearchStatus.TARGET_LOCATED


# ----------------------------------------------------------------------
# Bad poses hold
# ----------------------------------------------------------------------


@pytest.mark.parametrize("field_name", ["x", "y", "z", "yaw", "timestamp"])
def test_pose_with_nan_holds(field_name):
    planner = make_planner()
    bad_pose = dataclasses.replace(good_pose(1.0, 1.0, 0.0), **{field_name: NAN})
    result = planner.update(bad_pose, [], 0.0)
    assert result.status == SearchStatus.HOLD


def test_nan_hub_clock_holds():
    planner = make_planner()
    planner.update(good_pose(1.0, 1.0, 0.0), [], 0.0)
    result = planner.update(good_pose(1.0, 1.0, 0.0), [], NAN)
    assert result.status == SearchStatus.HOLD


def test_pose_from_the_future_holds():
    planner = make_planner()
    result = planner.update(good_pose(1.0, 1.0, 5.0), [], 0.0)  # 5 s ahead
    assert result.status == SearchStatus.HOLD


def test_pose_slightly_ahead_is_tolerated():
    """Small clock jitter between modules (under 0.1 s) is normal."""
    planner = make_planner()
    result = planner.update(good_pose(1.0, 1.0, 0.05), [], 0.0)
    assert result.status == SearchStatus.SEARCHING


# ----------------------------------------------------------------------
# A hover cycle breaks every streak (Rule 3: consecutive means consecutive)
# ----------------------------------------------------------------------


def test_hover_cycle_breaks_the_streak():
    planner = make_planner()
    planner.set_target(CubeColor.RED)
    bad_pose = Pose(MARGIN, MARGIN, ALTITUDE, 0.0, False, 0.2)

    planner.update(good_pose(MARGIN, MARGIN, 0.0), [sighting(CubeColor.RED, 5.0, 5.0, 0.0)], 0.0)
    planner.update(good_pose(MARGIN, MARGIN, 0.1), [sighting(CubeColor.RED, 5.0, 5.0, 0.1)], 0.1)
    held = planner.update(bad_pose, [sighting(CubeColor.RED, 5.0, 5.0, 0.2)], 0.2)
    assert held.status == SearchStatus.HOLD

    # Without the fix, this third good sighting would confirm (2 + 1).
    after = planner.update(
        good_pose(MARGIN, MARGIN, 0.3), [sighting(CubeColor.RED, 5.0, 5.0, 0.3)], 0.3
    )
    assert after.status == SearchStatus.SEARCHING

    # Two more fresh sightings complete a new streak of 3.
    planner.update(good_pose(MARGIN, MARGIN, 0.4), [sighting(CubeColor.RED, 5.0, 5.0, 0.4)], 0.4)
    final = planner.update(
        good_pose(MARGIN, MARGIN, 0.5), [sighting(CubeColor.RED, 5.0, 5.0, 0.5)], 0.5
    )
    assert final.status == SearchStatus.TARGET_LOCATED


# ======================================================================
# Review round 3. Tests above "teleport" the drone between waypoints.
# A real drone flies at a set speed and turns early (within the reach
# radius), and after a reroute it starts wherever it happens to be.
# The REALISTIC FLYER below does both, so these bugs can't hide.
# ======================================================================

TICK_SECONDS = 0.1
FLYER_SPEED = 1.0  # m/s, so 0.1 m per tick


def distance_to_rectangle(x, y, rectangle):
    """Floor distance from (x, y) to the rectangle (0 if inside)."""
    x_low, y_low, x_high, y_high = rectangle
    gap_x = max(x_low - x, 0.0, x - x_high)
    gap_y = max(y_low - y, 0.0, y - y_high)
    return math.hypot(gap_x, gap_y)


def step_toward(x, y, target):
    """Move one tick toward target at FLYER_SPEED."""
    step = FLYER_SPEED * TICK_SECONDS
    distance = math.hypot(target[0] - x, target[1] - y)
    if distance <= step:
        return target[0], target[1]
    return x + (target[0] - x) / distance * step, y + (target[1] - y) / distance * step


class RealisticFlight:
    """Flies a simulated drone using the planner's answers, one tick at a time."""

    def __init__(self, planner):
        self.planner = planner
        self.x = 0.0
        self.y = 0.0
        self.now = 0.0
        self.result = None
        self.event_names = []
        self.positions = []  # every position after the first waypoint is reached

    def tick(self):
        """One hub cycle. Returns False once the planner stops SEARCHING."""
        pose = good_pose(self.x, self.y, self.now)
        self.result = self.planner.update(pose, [], self.now)
        self.event_names = self.event_names + event_names(self.result)
        if self.result.status != SearchStatus.SEARCHING:
            return False
        self.x, self.y = step_toward(self.x, self.y, self.result.waypoint)
        self.now = round(self.now + TICK_SECONDS, 6)
        # Skip the takeoff hop from the origin: the hub plans that, not Search.
        if self.planner.next_waypoint_index >= 1:
            self.positions.append((self.x, self.y))
        return True

    def fly_until_done(self, max_ticks=20000):
        for tick_number in range(max_ticks):
            if not self.tick():
                return
        raise AssertionError("flight never finished")

    def fly_until_on_leg_at_or_past_x(self, leg_number, x_limit, max_ticks=20000):
        """Fly until the drone is on leg_number (flying -x) at or past x_limit."""
        for tick_number in range(max_ticks):
            self.tick()
            on_leg = self.planner.current_leg_number() == leg_number
            if on_leg and self.x <= x_limit:
                return
        raise AssertionError("never reached that point")

    def closest_approach(self, zones):
        closest = float("inf")
        for x, y in self.positions:
            for zone in zones:
                closest = min(closest, distance_to_rectangle(x, y, zone))
        return closest


# ----------------------------------------------------------------------
# Issue #2: corner cutting must not eat the safety buffer
# ----------------------------------------------------------------------


def test_clearance_is_reach_radius_plus_safety_buffer():
    """The rule behind the clearance. If someone changes one number, this
    still holds, so corner cutting can never use up the safety buffer."""
    assert AVOID_CLEARANCE == pytest.approx(WAYPOINT_REACHED_RADIUS + SAFETY_BUFFER)
    assert SAFETY_BUFFER > 0


CORNER_SCENARIOS = [
    [(5.0, 4.0, 8.0, 6.0)],            # the reviewers' standard zone (was 2.6 cm)
    [(5.0, 4.0, 8.0, 6.0), (0.0, 7.5, 2.0, 8.5)],
    [(6.0, 0.0, 7.0, 13.7)],           # wall to wall
    [(0.0, 6.0, FIELD_SIZE, 7.0)],     # full width
] + [[zone] for zone in STEP_OVER_ZONES] + [[zone] for zone in WALL_ZONES]


@pytest.mark.parametrize("zones", CORNER_SCENARIOS)
def test_outcome_corner_cutting_keeps_safety_buffer(zones):
    planner = make_planner()
    planner.set_avoid(zones)
    flight = RealisticFlight(planner)
    flight.fly_until_done()
    assert flight.result.status == SearchStatus.COVERAGE_COMPLETE
    assert flight.closest_approach(zones) >= SAFETY_BUFFER - 1e-6


def test_outcome_corner_cutting_keeps_safety_buffer_random_layouts():
    generator = random.Random(4485)
    for case_number in range(60):
        zones = []
        for zone_number in range(generator.randint(1, 3)):
            width = generator.uniform(0.5, 6.0)
            height = generator.uniform(0.5, 6.0)
            x_low = generator.uniform(0.0, FIELD_SIZE - width)
            y_low = generator.uniform(0.0, FIELD_SIZE - height)
            zones.append((x_low, y_low, x_low + width, y_low + height))

        planner = make_planner()
        planner.set_avoid(zones)
        flight = RealisticFlight(planner)
        flight.fly_until_done()
        closest = flight.closest_approach(zones)
        assert closest >= SAFETY_BUFFER - 1e-6, (
            "case " + str(case_number) + ": came within " + str(round(closest, 3))
            + " m of " + str(zones)
        )


# ----------------------------------------------------------------------
# Issue #1: a zone added mid-flight must never be crossed
# ----------------------------------------------------------------------


def test_zone_added_mid_flight_ahead_of_drone_is_not_crossed():
    """The reviewers' case: drone on leg 1 near (8, 3), zone added between
    it and the leg's start at (12.7, 3)."""
    planner = make_planner()
    flight = RealisticFlight(planner)
    flight.fly_until_on_leg_at_or_past_x(1, 8.0)

    new_zone = (9.5, 2.5, 10.5, 3.5)
    planner.set_avoid([new_zone])
    flight.positions = []  # measure only from the moment the zone exists
    flight.fly_until_done()

    assert flight.closest_approach([new_zone]) >= SAFETY_BUFFER - 1e-6
    assert flight.result.status == SearchStatus.COVERAGE_COMPLETE
    assert "COVERAGE_LIMITED" not in flight.event_names  # nothing was skipped


def test_zone_dropped_on_top_of_drone_ends_route_and_says_so():
    planner = make_planner()
    flight = RealisticFlight(planner)
    flight.fly_until_on_leg_at_or_past_x(1, 8.0)

    zone_over_drone = (flight.x - 0.5, flight.y - 0.5, flight.x + 0.5, flight.y + 0.5)
    planner.set_avoid([zone_over_drone])
    result = planner.update(good_pose(flight.x, flight.y, flight.now), [], flight.now)

    assert result.status == SearchStatus.COVERAGE_COMPLETE  # hub decides what's next
    assert result.waypoint is None
    assert "COVERAGE_LIMITED" in event_names(result)


def test_zone_added_right_beside_drone_is_passed_safely():
    """Drone ends up inside the new zone's clearance buffer, but not the zone.
    It must keep searching without entering the zone."""
    planner = make_planner()
    flight = RealisticFlight(planner)
    flight.fly_until_on_leg_at_or_past_x(1, 8.0)

    nearby_zone = (flight.x + 0.3, flight.y + 0.3, flight.x + 1.0, flight.y + 1.1)
    planner.set_avoid([nearby_zone])
    flight.positions = []
    flight.fly_until_done()

    assert flight.closest_approach([nearby_zone]) > 0.0  # never inside
    assert flight.result.status == SearchStatus.COVERAGE_COMPLETE


def test_zone_set_before_takeoff_needs_no_rejoin():
    planner = make_planner()
    planner.set_avoid([(5.0, 4.0, 8.0, 6.0)])
    assert not planner.needs_safe_rejoin


# ----------------------------------------------------------------------
# forget_cube: the hub calls it when a carried cube is dropped
# ----------------------------------------------------------------------


def test_forget_cube_means_it_must_be_found_again():
    planner = make_planner()
    planner.set_target(CubeColor.RED)
    red = sighting(CubeColor.RED, 5.0, 5.0, 0.0)
    located = feed_sightings(planner, [[red], [red], [red]])
    assert located.status == SearchStatus.TARGET_LOCATED

    planner.forget_cube(CubeColor.RED)
    result = planner.update(good_pose(MARGIN, MARGIN, 1.0), [], 1.0)
    assert result.status == SearchStatus.SEARCHING
