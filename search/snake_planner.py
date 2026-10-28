"""Snake (boustrophedon) search planner.

Implements docs/search-interface-contract.md. Pure computation: this file
never reads sensors, sends flight commands, sleeps, or reads the clock.
The hub passes in everything, including the current time.

Picture (y up, start zone [S] at the bottom-left origin):

    y=2s   +--------------->    leg 2 (flies +x)
           |
    y=1s   +---------------+    leg 1 (flies -x)
                           |
    y=0    [S]-------------+    leg 0 (flies +x)

Units: meters, radians, seconds. Field frame (see the contract).
"""

from __future__ import annotations

import math

from command_center.types import (
    CubeColor,
    Detection,
    Pose,
    SearchEvent,
    SearchResult,
    SearchStatus,
)

# Numbers from the contract's Rules section, gathered in one place.
WAYPOINT_REACHED_RADIUS = 0.3   # meters (Rule 1)
MAX_POSE_AGE = 0.5              # seconds before a pose counts as stale (HOLD)
MIN_CONFIDENCE = 0.6            # ignore detections below this (Rule 3)
CONFIRMATIONS_NEEDED = 3        # consecutive updates to confirm a cube (Rule 3)
CONFIRM_RADIUS = 0.3            # meters; sightings must agree this closely (Rule 3)
MAX_DETECTION_AGE = 0.5         # seconds; older camera sightings are ignored

# How far the route stays from every avoid zone (Rule 2). Built from its parts
# so no one can shrink one without seeing the others:
#   - The drone turns toward the next waypoint up to WAYPOINT_REACHED_RADIUS
#     early, cutting corners by about that much.
#   - What's left must still cover position error and overshoot.
# Both budgets are GUESSES until the drone's real accuracy is measured
# (no GPS, so it depends on the localization method).
POSITION_ERROR_BUDGET = 0.2     # meters the drone may be off from its believed pose
OVERSHOOT_BUDGET = 0.1          # meters the drone may swing wide past a turn
SAFETY_BUFFER = POSITION_ERROR_BUDGET + OVERSHOOT_BUDGET            # 0.3 m
AVOID_CLEARANCE = WAYPOINT_REACHED_RADIUS + SAFETY_BUFFER          # 0.6 m
CLOCK_TOLERANCE = 0.1           # seconds; timestamps further in the future are rejected


def horizontal_distance(x1, y1, x2, y2):
    """Straight-line distance on the floor, ignoring height."""
    return math.hypot(x2 - x1, y2 - y1)


def is_finite_number(value):
    """True for a real, finite number. False for NaN, infinity, None, text, or True/False.

    Needed because the depth camera reports NaN for pixels it can't measure,
    and every comparison with NaN is False, so NaN slips past normal checks.
    """
    if isinstance(value, bool):
        return False
    try:
        return math.isfinite(value)
    except TypeError:
        return False


class SnakePlanner:
    def __init__(self, field_width, field_length, altitude, spacing, margin):
        """Set up the planner. Called once before takeoff.

        field_width:  field size along x, meters
        field_length: field size along y, meters
        altitude:     flight height for every waypoint, meters
        spacing:      distance between legs, meters (from camera footprint, Q4)
        margin:       distance to stay away from the walls, meters
        """
        # Reject bad settings now, before takeoff, rather than fly a broken route.
        settings = {
            "field_width": field_width,
            "field_length": field_length,
            "altitude": altitude,
            "spacing": spacing,
            "margin": margin,
        }
        for name in settings:
            if not is_finite_number(settings[name]):
                raise ValueError(name + " must be a finite number, got " + repr(settings[name]))
        if field_width <= 0 or field_length <= 0:
            raise ValueError("field size must be positive")
        if altitude <= 0:
            raise ValueError("altitude must be positive")
        if spacing <= 0:
            raise ValueError("spacing must be positive")
        if margin < 0:
            raise ValueError("margin can't be negative (the drone would leave the field)")
        if 2 * margin >= field_width or 2 * margin >= field_length:
            raise ValueError("margin is too large for the field")

        self.field_width = field_width
        self.field_length = field_length
        self.altitude = altitude
        self.spacing = spacing
        self.margin = margin

        # The flyable area: the field shrunk by the margin on every side.
        self.min_x = margin
        self.max_x = field_width - margin
        self.min_y = margin
        self.max_y = field_length - margin

        # Command center inputs.
        self.target_color = None
        self.avoid_zones = []            # list of (x_low, y_low, x_high, y_high)

        # Timing and logging. (Set up before the route, which can queue an event.)
        self.search_start_time = None
        self.pending_events = []         # events waiting to go out on the next update

        # The route. Each entry is (leg_number, (x, y, z)).
        self.waypoints = []
        self.next_waypoint_index = 0
        self.coverage_limited = False    # True if zones cut off part of the field
        self.needs_safe_rejoin = False   # set by set_avoid(); checked on the next update
        self.build_route()

        # Detection memory.
        self.sighting_streaks = {}       # color -> list of (x, y, z), current streak
        self.last_counted_frame = {}     # color -> timestamp of the last sighting counted
        self.confirmed_cubes = {}        # color -> (x, y, z), every cube confirmed so far
        self.located_reported_for = None # color whose TARGET_LOCATED was already logged

    # ------------------------------------------------------------------
    # The three calls the hub makes
    # ------------------------------------------------------------------

    def set_target(self, color):
        """Which cube color to find. None clears it. Takes effect next update."""
        if color == self.target_color:
            return
        self.target_color = color
        self.located_reported_for = None
        self.pending_events.append(("TARGET_CHANGED", color, None))

    def set_avoid(self, rectangles):
        """Areas to stay out of, as (x0, y0, x1, y1). Replaces the previous list."""
        cleaned_zones = []
        for x0, y0, x1, y1 in rectangles:
            # Accept corners in any order.
            cleaned_zones.append((min(x0, x1), min(y0, y1), max(x0, x1), max(y0, y1)))
        self.avoid_zones = cleaned_zones

        # Rebuild the route, then restart from the beginning of the leg we were on.
        current_leg = self.current_leg_number()
        self.build_route()
        self.next_waypoint_index = self.first_index_of_leg_or_later(current_leg)

        # Mid-search, the drone is somewhere along the old route, and the hop
        # from there back onto the new route might cross the new zone. Only
        # update() knows where the drone really is, so it checks that hop.
        # (Before the search starts, the takeoff hop is the hub's job.)
        if self.search_start_time is not None:
            self.needs_safe_rejoin = True


    def forget_cube(self, color):
        """Forget where a cube of this color was confirmed.

        Called by the hub when a cube it was carrying is dropped: the old
        position is no longer true, so the cube must be found again.
        """
        if color in self.confirmed_cubes:
            del self.confirmed_cubes[color]
        self.sighting_streaks[color] = []
        if self.located_reported_for == color:
            self.located_reported_for = None


    def update(self, pose, detections, now):
        """Called every cycle (~10 Hz). Returns a SearchResult."""
        # 1. First call ever: start the search clock.
        if self.search_start_time is None:
            self.search_start_time = now
            self.pending_events.insert(0, ("SEARCH_STARTED", None, None))

        # 2. Pose check. A bad, old, or future-dated pose means we can't trust
        #    anything: hover.
        if not self.is_usable_pose(pose, now):
            # "Consecutive" sightings must come from consecutive working
            # cycles, so a hover cycle breaks every streak (Rule 3).
            self.sighting_streaks = {}
            return self.make_result(SearchStatus.HOLD, None, None, now)

        # 3. Feed this cycle's detections into the confirmation streaks.
        self.process_detections(detections, now)

        # 4. Target already confirmed? Then we're done searching (Rules 3 and 4).
        if self.target_color is not None and self.target_color in self.confirmed_cubes:
            target_position = self.confirmed_cubes[self.target_color]
            if self.located_reported_for != self.target_color:
                self.located_reported_for = self.target_color
                self.pending_events.append(
                    ("TARGET_LOCATED", self.target_color, target_position)
                )
            return self.make_result(
                SearchStatus.TARGET_LOCATED, None, target_position, now
            )

        # 5. Zones changed since the last cycle? Make sure the hop from where
        #    the drone is now back onto the route doesn't cross one.
        if self.needs_safe_rejoin:
            self.needs_safe_rejoin = False
            self.rejoin_route_from(pose.x, pose.y)

        # 6. Move on to the next waypoint once the current one is reached.
        if self.next_waypoint_index < len(self.waypoints):
            leg_number, waypoint = self.waypoints[self.next_waypoint_index]
            distance = horizontal_distance(pose.x, pose.y, waypoint[0], waypoint[1])
            if distance <= WAYPOINT_REACHED_RADIUS:
                self.next_waypoint_index = self.next_waypoint_index + 1

        # 7. Ran out of waypoints: the whole field has been swept.
        if self.next_waypoint_index >= len(self.waypoints):
            return self.make_result(SearchStatus.COVERAGE_COMPLETE, None, None, now)

        # 8. Otherwise keep flying the snake.
        leg_number, waypoint = self.waypoints[self.next_waypoint_index]
        return self.make_result(SearchStatus.SEARCHING, waypoint, None, now)

    # ------------------------------------------------------------------
    # Input checks
    # ------------------------------------------------------------------
    # Data from other modules can be wrong in ways that quietly break the
    # rules: NaN from the depth camera, clocks that disagree, or the same
    # camera frame handed over several cycles in a row. These checks turn
    # such data into "don't trust it" instead of letting it through.

    def is_usable_pose(self, pose, now):
        """True if the pose is valid, made of real numbers, and fresh.

        A pose stamped in the FUTURE also fails: it means the pose source and
        the hub disagree about the time, so the age can't be trusted.
        """
        if not pose.valid:
            return False
        for value in (pose.x, pose.y, pose.z, pose.yaw, pose.timestamp, now):
            if not is_finite_number(value):
                return False
        pose_age = now - pose.timestamp
        if pose_age > MAX_POSE_AGE:
            return False
        if pose_age < -CLOCK_TOLERANCE:
            return False
        return True

    def is_usable_detection(self, detection, now):
        """True if a detection is made of real numbers, plausible, and recent."""
        values = (detection.x, detection.y, detection.z, detection.confidence, detection.timestamp)
        for value in values:
            if not is_finite_number(value):
                return False
        if detection.confidence < 0.0 or detection.confidence > 1.0:
            return False
        detection_age = now - detection.timestamp
        if detection_age > MAX_DETECTION_AGE:
            return False
        if detection_age < -CLOCK_TOLERANCE:
            return False
        return True

    # ------------------------------------------------------------------
    # Detections (Rules 3 and 4)
    # ------------------------------------------------------------------

    def process_detections(self, detections, now):
        """Update each color's streak and confirm cubes seen 3 updates in a row.

        A streak is the run of consecutive updates that each saw the same
        color at roughly the same spot. Any update that misses the color,
        or sees it somewhere else, restarts that color's streak.

        Each sighting in a streak must come from a NEWER camera frame. If the
        camera is slower than the hub, the same frame can arrive twice; the
        repeat is skipped (it neither adds to nor breaks the streak), so one
        blurry frame can never count as three sightings.
        """
        # Colors are checked in a fixed order so results are deterministic (Rule 5).
        for color in CubeColor:
            best_sighting = self.best_detection_of_color(detections, color, now)

            if best_sighting is None:
                self.sighting_streaks[color] = []
                continue

            last_frame_time = self.last_counted_frame.get(color)
            if last_frame_time is not None and best_sighting.timestamp <= last_frame_time:
                continue  # same (or older) frame as last time: no new information
            self.last_counted_frame[color] = best_sighting.timestamp

            sighting_position = (best_sighting.x, best_sighting.y, best_sighting.z)
            streak = self.sighting_streaks.get(color, [])

            if self.agrees_with_streak(sighting_position, streak):
                streak.append(sighting_position)
            else:
                streak = [sighting_position]
            self.sighting_streaks[color] = streak

            if len(streak) >= CONFIRMATIONS_NEEDED and color not in self.confirmed_cubes:
                cube_position = self.average_position(streak)
                self.confirmed_cubes[color] = cube_position
                self.pending_events.append(("CUBE_SEEN", color, cube_position))

    def best_detection_of_color(self, detections, color, now):
        """The most confident usable detection of this color, or None if none qualify."""
        best = None
        for detection in detections:
            if detection.color != color:
                continue
            if not self.is_usable_detection(detection, now):
                continue
            if detection.confidence < MIN_CONFIDENCE:
                continue
            if best is None or detection.confidence > best.confidence:
                best = detection
        return best

    def agrees_with_streak(self, position, streak):
        """True if position is within CONFIRM_RADIUS of every sighting in the streak."""
        for earlier in streak:
            distance = horizontal_distance(position[0], position[1], earlier[0], earlier[1])
            if distance > CONFIRM_RADIUS:
                return False
        return True

    def average_position(self, positions):
        total_x = 0.0
        total_y = 0.0
        total_z = 0.0
        for x, y, z in positions:
            total_x = total_x + x
            total_y = total_y + y
            total_z = total_z + z
        count = len(positions)
        return (total_x / count, total_y / count, total_z / count)

    # ------------------------------------------------------------------
    # Rejoining the route after zones change mid-flight (Rule 2)
    # ------------------------------------------------------------------
    # The rebuilt route is safe, but the drone isn't on it: it's wherever it
    # was when the new zone arrived. This picks a safe way back on, in order:
    #   1. The earliest waypoint of the current leg reachable in a straight,
    #      clear line (usually the leg's start, as before).
    #   2. A side-step around the zone to the leg's start.
    #   3. The earliest clear waypoint of a later leg (skips some ground,
    #      so coverage is marked limited).
    #   4. None of those: end the route here (coverage limited). The hub decides.
    # Never crossing a zone beats searching more of the field.

    def rejoin_route_from(self, drone_x, drone_y):
        if self.next_waypoint_index >= len(self.waypoints):
            return  # route already finished

        # A zone dropped on top of the drone: there's no safe route from here.
        if self.point_inside_any_real_zone(drone_x, drone_y):
            self.end_route_at(self.next_waypoint_index)
            return

        # Inside the clearance buffer (near, but not in, a zone), every line
        # out "crosses" the buffer. Then only require not crossing a real zone.
        drone_in_buffer = self.point_inside_any_zone(drone_x, drone_y)
        drone_point = (drone_x, drone_y)

        current_leg, first_waypoint = self.waypoints[self.next_waypoint_index]

        # 1. Earliest clear waypoint on the current leg.
        index = self.next_waypoint_index
        while index < len(self.waypoints):
            leg_number, waypoint = self.waypoints[index]
            if leg_number != current_leg:
                break
            if self.hop_is_clear(drone_point, waypoint, drone_in_buffer):
                self.next_waypoint_index = index
                return
            index = index + 1
        first_later_index = index

        # 2. Side-step to the leg's start (not possible from inside the buffer).
        if not drone_in_buffer:
            leg_start = (first_waypoint[0], first_waypoint[1])
            side_step_points = self.side_step_around_zones(drone_point, leg_start)
            if side_step_points:
                new_waypoints = []
                for x, y in side_step_points:
                    if (x, y) == leg_start:
                        continue
                    new_waypoints.append((current_leg, (x, y, self.altitude)))
                insert_at = self.next_waypoint_index
                self.waypoints = (
                    self.waypoints[:insert_at] + new_waypoints + self.waypoints[insert_at:]
                )
                return

        # 3. Earliest clear waypoint on a later leg.
        index = first_later_index
        while index < len(self.waypoints):
            leg_number, waypoint = self.waypoints[index]
            if self.hop_is_clear(drone_point, waypoint, drone_in_buffer):
                self.next_waypoint_index = index
                self.mark_coverage_limited()
                return
            index = index + 1

        # 4. No safe way back on.
        self.end_route_at(self.next_waypoint_index)

    def hop_is_clear(self, drone_point, waypoint, drone_in_buffer):
        """True if flying straight from the drone to the waypoint is safe."""
        target = (waypoint[0], waypoint[1])
        if drone_in_buffer:
            return not self.segment_crosses_any_real_zone(drone_point, target)
        return not self.segment_crosses_any_zone(drone_point, target)

    def end_route_at(self, index):
        """Drop every waypoint from index on, and record that coverage is limited."""
        self.waypoints = self.waypoints[:index]
        self.mark_coverage_limited()

    def point_inside_any_real_zone(self, x, y):
        """True if (x, y) is strictly inside a zone itself (no clearance)."""
        for x_low, y_low, x_high, y_high in self.avoid_zones:
            if x_low < x < x_high and y_low < y < y_high:
                return True
        return False

    def segment_crosses_any_real_zone(self, point_a, point_b):
        """Like segment_crosses_any_zone, but against the zones themselves."""
        for zone in self.avoid_zones:
            if self.segment_crosses_rectangle(point_a, point_b, zone):
                return True
        return False

    # ------------------------------------------------------------------
    # Route building (Rules 1 and 2)
    # ------------------------------------------------------------------

    def build_route(self):
        """Lay out every waypoint of the snake, leg by leg.

        Two safeguards for zones that cut the field apart (review Bug 2):
          1. A zone spanning the field top to bottom is a wall the drone can't
             get around. The snake only sweeps the side the drone starts on.
          2. A final safety check: if any hop in the route would still cross a
             zone, the route ends before that hop. Missing some coverage is
             better than flying through a banned area.
        Either case sets coverage_limited and logs a COVERAGE_LIMITED event.
        """
        self.waypoints = []
        self.coverage_limited = False

        sweep_min_x, sweep_max_x = self.reachable_x_range()
        if sweep_min_x is None:
            self.mark_coverage_limited()
            return  # nothing reachable at all
        if sweep_max_x < self.max_x - 1e-9:
            self.mark_coverage_limited()  # a wall of zones cuts off the far side

        leg_y_values = self.compute_leg_y_values()
        previous_leg_last_point = None

        for leg_number in range(len(leg_y_values)):
            leg_y = leg_y_values[leg_number]

            # Even legs fly +x (left to right), odd legs fly -x.
            if leg_number % 2 == 0:
                start_x = sweep_min_x
                end_x = sweep_max_x
            else:
                start_x = sweep_max_x
                end_x = sweep_min_x

            leg_points = self.route_one_leg(leg_y, start_x, end_x)
            if not leg_points:
                continue  # whole leg is inside a zone

            # The step-over: getting from the end of the last leg to the start
            # of this one. Add a side-step if the straight hop crosses a zone.
            if previous_leg_last_point is not None:
                side_step_points = self.side_step_around_zones(
                    previous_leg_last_point, leg_points[0]
                )
                for x, y in side_step_points:
                    if (x, y) == leg_points[0]:
                        continue  # side-step already ends at the leg's start
                    self.waypoints.append((leg_number, (x, y, self.altitude)))

            for x, y in leg_points:
                self.waypoints.append((leg_number, (x, y, self.altitude)))
            previous_leg_last_point = leg_points[-1]

        if self.cut_route_at_first_unsafe_hop():
            self.mark_coverage_limited()

    def reachable_x_range(self):
        """The x range the snake can sweep, given walls of zones.

        A "wall" is a zone that, with clearance, spans the whole flyable height,
        so the drone can't pass it. The drone starts at the low-x side, so the
        sweep runs from there up to the first wall. Returns (None, None) if
        nothing is reachable.

            +---+#+-------+
            |   |#|       |
            | ✓ |#|  ✗    |     ✓ swept, ✗ unreachable
            |   |#|       |
            +---+#+-------+
        """
        walls = []
        for group in self.touching_zone_groups():
            # Overall extent of this group of touching zones (with clearance).
            group_low_x = group[0][0]
            group_low_y = group[0][1]
            group_high_x = group[0][2]
            group_high_y = group[0][3]
            for x_low, y_low, x_high, y_high in group:
                group_low_x = min(group_low_x, x_low)
                group_low_y = min(group_low_y, y_low)
                group_high_x = max(group_high_x, x_high)
                group_high_y = max(group_high_y, y_high)

            spans_full_height = group_low_y <= self.min_y and group_high_y >= self.max_y
            if spans_full_height:
                walls.append([group_low_x, group_high_x])
        walls.sort()

        sweep_low_x = self.min_x
        sweep_high_x = self.max_x
        for wall_low_x, wall_high_x in walls:
            if wall_high_x <= sweep_low_x:
                continue  # wall is behind us
            if wall_low_x <= sweep_low_x:
                sweep_low_x = wall_high_x  # wall covers the start side; begin past it
                continue
            sweep_high_x = min(sweep_high_x, wall_low_x)  # first wall ahead stops us
            break

        if sweep_low_x >= sweep_high_x:
            return None, None
        return sweep_low_x, sweep_high_x

    def touching_zone_groups(self):
        """Group zones (with clearance) that touch or overlap each other.

        Two zones stacked end to end act as one wall, so they must be judged
        together. Returns a list of groups; each group is a list of padded
        rectangles (x_low, y_low, x_high, y_high).
        """
        groups = []
        for zone in self.avoid_zones:
            rectangle = self.padded(zone)

            # Pull out every existing group this rectangle touches...
            merged_group = [rectangle]
            untouched_groups = []
            for group in groups:
                touches = False
                for other in group:
                    if self.rectangles_touch(rectangle, other):
                        touches = True
                        break
                if touches:
                    merged_group = merged_group + group
                else:
                    untouched_groups.append(group)

            # ...and replace them with one combined group.
            untouched_groups.append(merged_group)
            groups = untouched_groups
        return groups

    def rectangles_touch(self, first, second):
        """True if two rectangles overlap or share an edge."""
        overlap_in_x = first[0] <= second[2] and second[0] <= first[2]
        overlap_in_y = first[1] <= second[3] and second[1] <= first[3]
        return overlap_in_x and overlap_in_y

    def cut_route_at_first_unsafe_hop(self):
        """Safety net: end the route before any waypoint or hop inside a zone.

        Catches every case the route builder can't solve (e.g. two zones
        stacked into a wall, or a detour that runs into a second zone).
        Returns True if the route was cut.
        """
        for index in range(len(self.waypoints)):
            leg_number, waypoint = self.waypoints[index]
            if self.point_inside_any_zone(waypoint[0], waypoint[1]):
                self.waypoints = self.waypoints[:index]
                return True
            if index + 1 < len(self.waypoints):
                next_leg_number, next_waypoint = self.waypoints[index + 1]
                from_point = (waypoint[0], waypoint[1])
                to_point = (next_waypoint[0], next_waypoint[1])
                if self.segment_crosses_any_zone(from_point, to_point):
                    self.waypoints = self.waypoints[: index + 1]
                    return True
        return False

    def point_inside_any_zone(self, x, y):
        """True if (x, y) is strictly inside a zone plus clearance. Edges are fine."""
        for zone in self.avoid_zones:
            x_low, y_low, x_high, y_high = self.padded(zone)
            if x_low + 1e-9 < x < x_high - 1e-9 and y_low + 1e-9 < y < y_high - 1e-9:
                return True
        return False

    def mark_coverage_limited(self):
        """Record (once per route build) that part of the field can't be searched."""
        if not self.coverage_limited:
            self.coverage_limited = True
            self.pending_events.append(("COVERAGE_LIMITED", None, None))

    def side_step_around_zones(self, from_point, to_point):
        """Extra points needed to hop from one leg to the next without
        crossing an avoid zone. Returns [] if the straight hop is clear.

        The fix slides the hop sideways (along x) until it clears the zone:

            leg 2  +--------------          leg 2  +----+---------
                   |                                    |
                   | <- crosses zone        zone        | <- moved past it
                   |                                    |
            leg 1  +--------------          leg 1  +----+---------
        """
        if not self.segment_crosses_any_zone(from_point, to_point):
            return []

        # The x range covered by every zone (plus clearance) the hop crosses.
        blocked_low_x = None
        blocked_high_x = None
        for zone in self.avoid_zones:
            padded_zone = self.padded(zone)
            if self.segment_crosses_rectangle(from_point, to_point, padded_zone):
                if blocked_low_x is None or padded_zone[0] < blocked_low_x:
                    blocked_low_x = padded_zone[0]
                if blocked_high_x is None or padded_zone[2] > blocked_high_x:
                    blocked_high_x = padded_zone[2]

        # Two candidate x positions: just left or just right of the blocked range.
        # Try the one closer to where the hop already is first.
        hop_x = from_point[0]
        candidates = [blocked_low_x, blocked_high_x]
        if abs(blocked_high_x - hop_x) < abs(blocked_low_x - hop_x):
            candidates = [blocked_high_x, blocked_low_x]

        for side_x in candidates:
            if side_x < self.min_x or side_x > self.max_x:
                continue  # would leave the flyable area
            corner_a = (side_x, from_point[1])
            corner_b = (side_x, to_point[1])
            # All three new hops must be clear.
            if self.segment_crosses_any_zone(from_point, corner_a):
                continue
            if self.segment_crosses_any_zone(corner_a, corner_b):
                continue
            if self.segment_crosses_any_zone(corner_b, to_point):
                continue
            return [corner_a, corner_b]

        # Neither side works (zones packed tightly). Return no side-step; the
        # safety net in build_route sees the straight hop crosses and ends the
        # route before it.
        return []

    def padded(self, zone):
        """The zone grown by AVOID_CLEARANCE on every side."""
        x_low, y_low, x_high, y_high = zone
        return (
            x_low - AVOID_CLEARANCE,
            y_low - AVOID_CLEARANCE,
            x_high + AVOID_CLEARANCE,
            y_high + AVOID_CLEARANCE,
        )

    def segment_crosses_any_zone(self, point_a, point_b):
        for zone in self.avoid_zones:
            if self.segment_crosses_rectangle(point_a, point_b, self.padded(zone)):
                return True
        return False

    def segment_crosses_rectangle(self, point_a, point_b, rectangle):
        """True if the straight line A->B passes through the rectangle's inside.

        Running along an edge or touching a corner does not count.

        Method (Liang-Barsky clipping): describe the line as A + t*(B - A)
        for t from 0 to 1. Each of the 4 rectangle edges cuts off part of
        that t range. If any of the line is left over, it's inside.
        """
        ax, ay = point_a
        bx, by = point_b
        x_low, y_low, x_high, y_high = rectangle
        delta_x = bx - ax
        delta_y = by - ay

        t_enter = 0.0  # latest point where the line has entered every edge
        t_exit = 1.0   # earliest point where the line leaves some edge

        # One (direction, distance) pair per edge: left, right, bottom, top.
        edges = [
            (-delta_x, ax - x_low),
            (delta_x, x_high - ax),
            (-delta_y, ay - y_low),
            (delta_y, y_high - ay),
        ]
        for direction, distance in edges:
            if direction == 0:
                # Line is parallel to this edge. Outside it (or on it) = no hit.
                if distance <= 0:
                    return False
                continue
            t = distance / direction
            if direction < 0:
                t_enter = max(t_enter, t)
            else:
                t_exit = min(t_exit, t)

        return t_enter < t_exit - 1e-9

    def compute_leg_y_values(self):
        """The y position of every leg, spaced `spacing` apart.

        Adds a final leg along the far edge if the spacing doesn't land on it
        exactly, so the top strip of the field isn't skipped.
        """
        usable_length = self.max_y - self.min_y
        full_steps = int(math.floor(usable_length / self.spacing + 1e-9))

        leg_y_values = []
        for step in range(full_steps + 1):
            leg_y_values.append(self.min_y + step * self.spacing)

        if self.max_y - leg_y_values[-1] > 1e-6:
            leg_y_values.append(self.max_y)
        return leg_y_values

    def route_one_leg(self, leg_y, start_x, end_x):
        """Points (x, y) for one leg, detouring around avoid zones (Rule 2).

        Without zones this is just [start, end]. When a zone blocks the leg,
        the drone stops before it, side-steps above (or below) it, flies past,
        and steps back onto the leg:

                 +-------+
            -----+ zone  +-----     becomes      ----+         +----
                 +-------+                           |  zone   |
                                                     +---------+ (detour)
        """
        # Step-overs between legs are handled separately in side_step_around_zones.
        flying_right = end_x > start_x
        leg_length = abs(end_x - start_x)

        # Turn each blocked span into (entry_x, exit_x, zone_low_y, zone_high_y),
        # where entry is the side the drone reaches first. Keep only spans
        # that actually overlap this leg.
        spans_in_travel_order = []
        for span in self.blocked_spans_on_leg(leg_y):
            span_low_x, span_high_x, zone_low_y, zone_high_y = span
            if flying_right:
                entry_x = span_low_x
                exit_x = span_high_x
            else:
                entry_x = span_high_x
                exit_x = span_low_x

            entry_distance = self.distance_along_leg(entry_x, start_x, flying_right)
            exit_distance = self.distance_along_leg(exit_x, start_x, flying_right)
            if exit_distance <= 0 or entry_distance >= leg_length:
                continue  # entirely beyond one end of the leg
            spans_in_travel_order.append((entry_x, exit_x, zone_low_y, zone_high_y))

        # Visit blocked spans in the order the drone meets them.
        if not flying_right:
            spans_in_travel_order.reverse()

        # A zone touching a wall can cover the leg's start or end (review Bug 1).
        # Skip that part of the leg so no waypoint lands inside a zone. If the
        # zone's edge is close to this leg, fly along the edge for that part
        # instead, so the floor right beside the zone is still seen:
        #
        #   leg  ======+------------        (zone's edge is just off the leg)
        #   edge -----+|                    fly the edge, then step onto the leg
        #        zone  |
        leg_start_x = start_x
        leg_end_x = end_x
        start_edge_points = []
        end_edge_points = []

        if spans_in_travel_order:
            first_entry_x, first_exit_x, first_low_y, first_high_y = spans_in_travel_order[0]
            first_covers_start = self.distance_along_leg(first_entry_x, start_x, flying_right) <= 0
            if first_covers_start:
                edge_y = self.nearby_edge_y(first_low_y, first_high_y, leg_y)
                first_covers_end = (
                    self.distance_along_leg(first_exit_x, start_x, flying_right) >= leg_length
                )
                if first_covers_end:
                    # The whole leg is blocked: fly the zone's edge, or skip the leg.
                    if edge_y is None:
                        return []
                    return [(start_x, edge_y), (end_x, edge_y)]
                if edge_y is not None:
                    start_edge_points = [(start_x, edge_y), (first_exit_x, edge_y)]
                leg_start_x = first_exit_x
                spans_in_travel_order.pop(0)

        if spans_in_travel_order:
            last_entry_x, last_exit_x, last_low_y, last_high_y = spans_in_travel_order[-1]
            last_covers_end = (
                self.distance_along_leg(last_exit_x, start_x, flying_right) >= leg_length
            )
            if last_covers_end:
                edge_y = self.nearby_edge_y(last_low_y, last_high_y, leg_y)
                if edge_y is not None:
                    end_edge_points = [(last_entry_x, edge_y), (end_x, edge_y)]
                leg_end_x = last_entry_x
                spans_in_travel_order.pop()

        points = start_edge_points + [(leg_start_x, leg_y)]
        for entry_x, exit_x, zone_low_y, zone_high_y in spans_in_travel_order:
            detour_y = self.choose_detour_y(zone_low_y, zone_high_y)
            if detour_y is None:
                # No room to go around: end this leg before the zone. A single
                # full-height zone never gets here (reachable_x_range stops the
                # sweep first); stacked zones can. The safety net in build_route
                # then ends the route rather than let the next hop cross.
                points.append((entry_x, leg_y))
                return self.drop_repeated_points(points)

            points.append((entry_x, leg_y))
            points.append((entry_x, detour_y))
            points.append((exit_x, detour_y))
            points.append((exit_x, leg_y))

        points.append((leg_end_x, leg_y))
        points = points + end_edge_points
        return self.drop_repeated_points(points)

    def nearby_edge_y(self, zone_low_y, zone_high_y, leg_y):
        """The y of the zone's nearest edge (plus clearance) if it's close to this leg.

        "Close" means within one leg spacing, so flying it covers floor this
        leg would have seen. Returns None if no edge is close or inside the
        flyable area.
        """
        best_edge_y = None
        candidates = [zone_low_y - AVOID_CLEARANCE, zone_high_y + AVOID_CLEARANCE]
        for edge_y in candidates:
            if edge_y < self.min_y or edge_y > self.max_y:
                continue
            if abs(edge_y - leg_y) >= self.spacing:
                continue
            if best_edge_y is None or abs(edge_y - leg_y) < abs(best_edge_y - leg_y):
                best_edge_y = edge_y
        return best_edge_y

    def distance_along_leg(self, x, start_x, flying_right):
        """How far x is from the leg's start, measured in the travel direction.

        Negative means behind the start; more than the leg length means past the end.
        """
        if flying_right:
            return x - start_x
        return start_x - x

    def blocked_spans_on_leg(self, leg_y):
        """Stretches of this leg that pass through (or too close to) an avoid zone.

        Each span is [x_low, x_high, zone_y_low, zone_y_high], sorted by x_low.
        Spans that overlap are merged into one.
        """
        spans = []
        for x_low, y_low, x_high, y_high in self.avoid_zones:
            if y_low - AVOID_CLEARANCE <= leg_y <= y_high + AVOID_CLEARANCE:
                spans.append([
                    x_low - AVOID_CLEARANCE,
                    x_high + AVOID_CLEARANCE,
                    y_low,
                    y_high,
                ])

        spans.sort()

        merged = []
        for span in spans:
            if merged and span[0] <= merged[-1][1]:
                last = merged[-1]
                last[1] = max(last[1], span[1])
                last[2] = min(last[2], span[2])
                last[3] = max(last[3], span[3])
            else:
                merged.append(span)
        return merged

    def choose_detour_y(self, zone_low_y, zone_high_y):
        """A y value to fly along while passing a zone. Prefers above, then below.

        Returns None if neither side fits inside the flyable area.
        If the detour runs into a different zone, the safety net in
        build_route ends the route there.
        """
        above = zone_high_y + AVOID_CLEARANCE
        if above <= self.max_y:
            return above
        below = zone_low_y - AVOID_CLEARANCE
        if below >= self.min_y:
            return below
        return None

    def drop_repeated_points(self, points):
        """Remove back-to-back duplicates (e.g. a zone touching the leg's end)."""
        cleaned = []
        for point in points:
            if cleaned:
                previous = cleaned[-1]
                if horizontal_distance(point[0], point[1], previous[0], previous[1]) < 1e-6:
                    continue
            cleaned.append(point)
        return cleaned

    # ------------------------------------------------------------------
    # Small helpers
    # ------------------------------------------------------------------

    def current_leg_number(self):
        """The leg we're flying now (the last leg if the route is finished)."""
        if not self.waypoints:
            return 0
        index = min(self.next_waypoint_index, len(self.waypoints) - 1)
        leg_number, waypoint = self.waypoints[index]
        return leg_number

    def first_index_of_leg_or_later(self, leg_number):
        for index in range(len(self.waypoints)):
            waypoint_leg, waypoint = self.waypoints[index]
            if waypoint_leg >= leg_number:
                return index
        return len(self.waypoints)

    def make_result(self, status, waypoint, target_position, now):
        """Package a SearchResult and flush pending events into it."""
        elapsed = now - self.search_start_time

        events = []
        for name, color, position in self.pending_events:
            if position is None:
                events.append(SearchEvent(name, elapsed, color))
            else:
                events.append(SearchEvent(name, elapsed, color, position[0], position[1]))
        self.pending_events = []

        if self.waypoints:
            progress = min(self.next_waypoint_index / len(self.waypoints), 1.0)
        else:
            progress = 1.0

        return SearchResult(status, waypoint, target_position, progress, events)