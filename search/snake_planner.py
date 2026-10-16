"""Snake (boustrophedon) search planner.

Implements docs/search-interface-contract.md. Pure computation: this file
never reads sensors, sends flight commands, sleeps or reads the clock.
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

from mission_control.types import (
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
AVOID_CLEARANCE = 0.3           # meters of extra room kept around avoid zones (Rule 2)


def horizontal_distance(x1, y1, x2, y2):
    """Straight-line distance on the floor, ignoring height."""
    return math.hypot(x2 - x1, y2 - y1)

# SnakePlanner plans a snake pattern sweep of the field to find a target cube.
# Each update() call, the hub passes in the drone's pose and camera detections.
# Pose is where the drone is and which way it's facing right now. 
# Detections are the list of cubes the camera spotted this cycle, already converted
# to field coordinates.
# The planner returns where to fly next or reports the target found,
# the field fully swept or a hold when the pose can't be trusted.
# Moves around avoid zones and confirms a cube only after repeated sightings.
class SnakePlanner:
    def __init__(self, field_width, field_length, altitude, spacing, margin):
        """Set up the planner. Called once before takeoff.

        field_width:  field size along x, meters
        field_length: field size along y, meters
        altitude:     flight height for every waypoint, meters
        spacing:      distance between legs, meters (from camera footprint, Q4)
        margin:       distance to stay away from the walls, meters
        """
        if spacing <= 0:
            raise ValueError("spacing must be positive")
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

        # Mission inputs.
        self.target_color = None
        self.avoid_zones = []            # list of (x_low, y_low, x_high, y_high)

        # The route. Each entry is (leg_number, (x, y, z)).
        self.waypoints = []
        self.next_waypoint_index = 0
        self.build_route()

        # Detection memory.
        self.sighting_streaks = {}       # color -> list of (x, y, z), current streak
        self.confirmed_cubes = {}        # color -> (x, y, z), every cube confirmed so far
        self.located_reported_for = None # color whose TARGET_LOCATED was already logged

        # Timing and logging.
        self.search_start_time = None
        self.pending_events = []         # events waiting to go out on the next update

    # ------------------------------------------------------------------
    # The three calls the hub makes
    # ------------------------------------------------------------------

    # Tells Search which cube color to find. Set None clears the target.
    # Safe to call any time and takes effect on the next update() call. If
    # that color was already confirmed earlier then the next update() returns
    # TARGET_LOCATED right away instead of re-sweeping.
    def set_target(self, color):
        if color == self.target_color:
            return

        self.target_color = color
        self.located_reported_for = None
        self.pending_events.append(("TARGET_CHANGED", color, None))

    # Tells Search which areas to stay out of, using (x0, y0, x1, y1) in meters.
    # Replaces the previous list. Set [] to clear. The route is rebuilt to detour
    # around the zones and the current leg restarts from its beginning.
    def set_avoid(self, rectangles):        
        cleaned_zones = []

        for x0, y0, x1, y1 in rectangles:
            # Accept corners in any order.
            cleaned_zones.append((min(x0, x1), min(y0, y1), max(x0, x1), max(y0, y1)))

        self.avoid_zones = cleaned_zones

        # Rebuild the route then restart from the beginning of the leg we were on.
        current_leg = self.current_leg_number()

        self.build_route()
        self.next_waypoint_index = self.first_index_of_leg_or_later(current_leg)

    # This is the main call done once per hub cycle of ~10 Hz. Returns a SearchResult.
    # Takes the drone's pose, this cycle's camera detections and the hub's current time.
    # Returns one of:
    #   SEARCHING           - fly to result.waypoint.
    #   TARGET_LOCATED      - target confirmed at result.target_pos.
    #   COVERAGE_COMPLETE   - whole field swept and target not found.
    #   HOLD                - pose invalid or stale so just hover.
    # Also returns any new log events in result.events.
    def update(self, pose, detections, now):
        # 1. First call ever: start the search clock.
        if self.search_start_time is None:
            self.search_start_time = now
            self.pending_events.insert(0, ("SEARCH_STARTED", None, None))

        # 2. Pose check. A bad or old pose means we can't trust anything: hover.
        pose_age = now - pose.timestamp
        if not pose.valid or pose_age > MAX_POSE_AGE:
            return self.make_result(SearchStatus.HOLD, None, None, now)

        # 3. Feed this cycle's detections into the confirmation streaks.
        self.process_detections(detections)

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

        # 5. Move on to the next waypoint once the current one is reached.
        if self.next_waypoint_index < len(self.waypoints):
            leg_number, waypoint = self.waypoints[self.next_waypoint_index]
            distance = horizontal_distance(pose.x, pose.y, waypoint[0], waypoint[1])

            if distance <= WAYPOINT_REACHED_RADIUS:
                self.next_waypoint_index = self.next_waypoint_index + 1

        # 6. Ran out of waypoints: the whole field has been swept.
        if self.next_waypoint_index >= len(self.waypoints):
            return self.make_result(SearchStatus.COVERAGE_COMPLETE, None, None, now)

        # 7. Otherwise keep flying the snake.
        leg_number, waypoint = self.waypoints[self.next_waypoint_index]

        return self.make_result(SearchStatus.SEARCHING, waypoint, None, now)

    # ------------------------------------------------------------------
    # Detections (Rules 3 and 4)
    # ------------------------------------------------------------------
    # Decides which camera sightings to trust.
    # Each cycle, the most confident sighting of each color is checked
    # against that color's recent sightings. 
    # A cube is confirmed only after 3 updates in a row see it 
    # in the same spot (within 0.3 m). 
    # A miss or a jump starts the count over. 
    # Confirmed cubes are remembered for the rest of the mission, so a 
    # target set later can be located instantly.

    def process_detections(self, detections):
        """Update each color's streak and confirm cubes seen 3 updates in a row.

        A streak is the run of consecutive updates that each saw the same
        color at roughly the same spot. Any update that misses the color
        or sees it somewhere else, restarts that color's streak.
        """
        # Colors are checked in a fixed order so results are deterministic (Rule 5).
        for color in CubeColor:
            best_sighting = self.best_detection_of_color(detections, color)

            if best_sighting is None:
                self.sighting_streaks[color] = []
                continue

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

    def best_detection_of_color(self, detections, color):
        """The most confident detection of this color, or None if none qualify."""
        best = None

        for detection in detections:
            if detection.color != color:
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
    # Route building (Rules 1 and 2)
    # ------------------------------------------------------------------
    # Turns the field into the list of waypoints the drone flies.
    # The field (minus the wall margin) is split into legs `spacing` apart.
    # Legs alternate direction to form the snake. Where a leg would pass
    # through an avoid zone, the drone side-steps around it and rejoins the
    # leg. The hop between legs gets the same treatment.
    # Built once at startup and rebuilt whenever set_avoid() changes the zones.

    def build_route(self):
        """Lay out every waypoint of the snake, leg by leg."""
        self.waypoints = []
        leg_y_values = self.compute_leg_y_values()
        previous_leg_last_point = None

        for leg_number in range(len(leg_y_values)):
            leg_y = leg_y_values[leg_number]

            # Even legs fly +x (left to right), odd legs fly -x.
            if leg_number % 2 == 0:
                start_x = self.min_x
                end_x = self.max_x
            else:
                start_x = self.max_x
                end_x = self.min_x

            leg_points = self.route_one_leg(leg_y, start_x, end_x)

            # The step-over: getting from the end of the last leg to the start
            # of this one. Add a side-step if the straight hop crosses a zone.
            if previous_leg_last_point is not None:
                side_step_points = self.side_step_around_zones(
                    previous_leg_last_point, leg_points[0]
                )

                for x, y in side_step_points:
                    self.waypoints.append((leg_number, (x, y, self.altitude)))

            for x, y in leg_points:
                self.waypoints.append((leg_number, (x, y, self.altitude)))

            previous_leg_last_point = leg_points[-1]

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

        # TODO: neither side works (zones packed tightly). Keep the straight
        # hop for now; a test will flag the setup if it ever matters.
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
        blocked_spans = self.blocked_spans_on_leg(leg_y)

        # Visit blocked spans in the order the drone meets them.
        if not flying_right:
            blocked_spans.reverse()

        points = [(start_x, leg_y)]

        for span in blocked_spans:
            span_low_x, span_high_x, zone_low_y, zone_high_y = span

            if flying_right:
                entry_x = span_low_x
                exit_x = span_high_x
            else:
                entry_x = span_high_x
                exit_x = span_low_x

            # Keep entry and exit inside the flyable area.
            entry_x = min(max(entry_x, self.min_x), self.max_x)
            exit_x = min(max(exit_x, self.min_x), self.max_x)

            detour_y = self.choose_detour_y(zone_low_y, zone_high_y)

            if detour_y is None:
                # No room to go around: end this leg before the zone.
                # TODO: decide with the team (resume from the far side instead?).
                points.append((entry_x, leg_y))

                return self.drop_repeated_points(points)

            points.append((entry_x, leg_y))
            points.append((entry_x, detour_y))
            points.append((exit_x, detour_y))
            points.append((exit_x, leg_y))

        points.append((end_x, leg_y))

        return self.drop_repeated_points(points)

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
        TODO: the detour itself could cross a different zone.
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
