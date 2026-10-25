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

import math
import time

import pytest

from mission_control.types import CubeColor, Detection, Pose, SearchStatus
from search.snake_planner import SnakePlanner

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

    clearance = 0.3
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

    clearance = 0.3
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
    near_side = (MARGIN, MARGIN, 6.0 - 0.3, FIELD_SIZE - MARGIN)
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
    near_side = (MARGIN, MARGIN, 6.0 - 0.3, FIELD_SIZE - MARGIN)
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


def feed_sightings(planner, sightings_per_update):
    """Call update once per entry; each entry is the detection list for that cycle."""
    result = None
    now = 0.0
    for detections in sightings_per_update:
        result = planner.update(good_pose(MARGIN, MARGIN, now), detections, now)
        now = now + 0.1
    return result


def test_target_confirmed_after_three_consecutive_sightings():
    planner = make_planner()
    planner.set_target(CubeColor.YELLOW)
    yellow = sighting(CubeColor.YELLOW, 6.4, 2.0, 0.0)

    after_two = feed_sightings(planner, [[yellow], [yellow]])
    assert after_two.status == SearchStatus.SEARCHING

    after_three = planner.update(good_pose(MARGIN, MARGIN, 0.2), [yellow], 0.2)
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
        result = planner.update(good_pose(MARGIN, MARGIN, now), [yellow], now)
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
        result = planner.update(good_pose(0.0, 0.0, now), [yellow], now)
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