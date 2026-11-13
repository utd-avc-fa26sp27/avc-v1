"""Command center hub: runs the mission as a state machine.

Follows Isaac's FSM draft 2 (command_center/FSM_Draft_2.png). Every tick
(~10 Hz) the hub:
    1. Reads the drone's pose and any new voice commands.
    2. Checks the two "from many states" rules FIRST, so they're never
       delayed by a tick:
         - Emergency (abort command or the time limit), from any state
         - Cube dropped, from any state after pickup
    3. Runs the current state's behavior. Only that state's modules are
       called, so the drone can't search while picking up a cube.
    4. If the behavior reports an event, follows TRANSITIONS to the next
       state, logs it, and runs that state's one-time entry action.

Style: Moore-style states with one-time entry actions. A state can
transition to ITSELF (Pickup and Read NFC retries): that re-runs its entry
action, i.e. a fresh attempt.

HOW TO CHANGE THE MISSION:
    - Mission settings (field, start corner, time limit, altitudes, ...):
                        a config file, see command_center/mission_config.py.
                        No code change needed (requirement SYS-16).
    - Change an arrow:  edit TRANSITIONS.
    - Add a state:      add it to State, give it a row in TRANSITIONS, and
                        write enter_<state>() / tick_<state>() (both optional).
    - Tune a number:    edit the tuning settings below.
The hub checks TRANSITIONS on startup and refuses to run if it's broken.

Marked PLACEHOLDER = a guess until measured or decided.
Marked SUGGESTED   = not in draft 2 yet; proposed to Isaac.
"""

from __future__ import annotations

import math
import time
from enum import Enum

from command_center.mission_config import MissionConfig, home_position, start_zone_margin
from command_center.types import CubeColor, SearchStatus

# ----------------------------------------------------------------------
# Tuning settings (mission settings live in the config, not here)
# ----------------------------------------------------------------------

TICK_HZ = 10
CENTER_TOLERANCE = 0.10          # meters off-center that counts as centered. PLACEHOLDER
CENTER_TIMEOUT = 15.0            # seconds to center before giving up. PLACEHOLDER
SETTLE_TIME = 1.0                # seconds to hover, centered, before landing (lets the
                                 # drone level out so the fixed camera points down). PLACEHOLDER
PICKUP_MAX_ATTEMPTS = 3          # SUGGESTED (draft 2 retries without a limit)
NFC_MAX_RETRIES = 3              # draft 2: "NFC message read or 3 retries"
REQUIRE_START_COMMAND = True     # SUGGESTED: color alone shouldn't launch the drone


# ----------------------------------------------------------------------
# States and transitions: the mission, as data
# ----------------------------------------------------------------------


class State(Enum):
    STANDBY = "STANDBY"
    TAKEOFF = "TAKEOFF"
    SEARCH = "SEARCH"
    CENTER_ON_CUBE = "CENTER_ON_CUBE"
    LAND = "LAND"
    PICKUP = "PICKUP"
    READ_NFC = "READ_NFC"
    RETURN = "RETURN"
    CENTER_ON_START = "CENTER_ON_START"
    FINISH = "FINISH"
    EMERGENCY_LAND = "EMERGENCY_LAND"


# In state X, event "y" moves the hub to state Z.
TRANSITIONS = {
    State.STANDBY:         {"ready": State.TAKEOFF},
    State.TAKEOFF:         {"airborne_without_cube": State.SEARCH,
                            "airborne_with_cube": State.RETURN},
    State.SEARCH:          {"cube_found": State.CENTER_ON_CUBE,
                            "search_exhausted": State.RETURN},          # SUGGESTED
    State.CENTER_ON_CUBE:  {"centered": State.LAND,
                            "cube_lost": State.SEARCH},                 # SUGGESTED
    State.LAND:            {"landed_at_cube": State.PICKUP,
                            "landed_at_start": State.FINISH},
    State.PICKUP:          {"cube_retrieved": State.READ_NFC,
                            "retry": State.PICKUP,
                            "grab_failed": State.TAKEOFF},              # SUGGESTED
    State.READ_NFC:        {"nfc_done": State.TAKEOFF,
                            "retry": State.READ_NFC},
    State.RETURN:          {"arrived": State.CENTER_ON_START},
    State.CENTER_ON_START: {"centered": State.LAND,
                            "timeout": State.LAND},                     # SUGGESTED
    State.EMERGENCY_LAND:  {"landed": State.FINISH},
    State.FINISH:          {},
}

# "Any state after pickup" in draft 2: where a dropped cube is checked for.
AFTER_PICKUP_STATES = {
    State.READ_NFC, State.TAKEOFF, State.RETURN, State.CENTER_ON_START, State.LAND,
}

# States where the emergency rule doesn't apply (not flying, or already landing).
NO_EMERGENCY_STATES = {State.STANDBY, State.EMERGENCY_LAND, State.FINISH}

# SUGGESTED: a new target before pickup sends the hub from these back to
# Search (busy with the old cube, or heading home after a search that came up
# empty). Search remembers every cube it has seen, so a color it already saw
# is found again right away. Standby, Takeoff and Search just keep going.
RESTART_SEARCH_STATES = {
    State.CENTER_ON_CUBE, State.LAND, State.PICKUP, State.RETURN, State.CENTER_ON_START,
}


def check_transitions(transitions):
    """Catch editing mistakes in TRANSITIONS before anything flies."""
    for state in State:
        if state not in transitions:
            raise ValueError("TRANSITIONS has no row for " + state.name)
    for from_state in transitions:
        for event in transitions[from_state]:
            to_state = transitions[from_state][event]
            if not isinstance(to_state, State):
                raise ValueError(from_state.name + " --" + event + "--> " + repr(to_state)
                                 + " is not a State")


# ----------------------------------------------------------------------
# Modules: what the hub plugs into
# ----------------------------------------------------------------------


class Modules:
    """Every module the hub talks to, in one bundle. Real modules or fakes.

    The calls below are the DRAFT contracts. Every call must return right
    away; the hub checks progress on later ticks.

      search      SnakePlanner: set_target, set_avoid, update, forget_cube (real)
      pose_source get_pose(now) -> Pose (field frame)
      camera      get_detections(now) -> list of Detection (field frame)
                  get_offset(target, now) -> (dx, dy) meters from the drone to
                    target, or None if not visible. target is a CubeColor or
                    "start" (the start-area marker).
      voice       get_commands(now) -> list of dicts:
                    {"kind": "target", "color": CubeColor}
                    {"kind": "start"} / {"kind": "abort"}
                    {"kind": "avoid", "zones": [(x0, y0, x1, y1), ...]}
      flight      Wraps movement/movement.py (pymavlink). Field frame, meters;
                  converting to MAVLink NED happens inside flight, not here.
                  prepare()            connect, guided mode, arm
                  preflight_status()   "PENDING" | "READY" | "FAILED"
                  takeoff(altitude)    arms first if needed (ArduPilot
                                       disarms after landing)
                  go_to(x, y, z), hold(), land()
                  is_airborne()        off the ground
                  has_arrived()        reached the last takeoff altitude
                                       or go_to target (within tolerance)
                  has_landed()         on the ground
      claw        send_open(now), send_close(now)
                  get_state(now) -> "OPEN" | "CLOSED" | "MOVING" | "FAULT"
                  has_cube(now) -> True / False   PLACEHOLDER: what really
                    detects a dropped cube is TBD (draft 2 question)
      payload     The RFID/NFC reader (Isaac's "Payload" section; Sriram).
                  start_read(now)
                  get_result(now) -> None (still reading) | message text |
                    "FAILED"
                  report_message(message)  send the decoded message to the
                    ground station (requirement); returns right away
    """

    def __init__(self, search, pose_source, camera, voice, flight, claw, payload):
        self.search = search
        self.pose_source = pose_source
        self.camera = camera
        self.voice = voice
        self.flight = flight
        self.claw = claw
        self.payload = payload


# ----------------------------------------------------------------------
# The hub
# ----------------------------------------------------------------------


class Hub:
    """config: a MissionConfig (field, start corner, time limit, altitudes, ...).
    Leave it out to use the standard competition settings."""

    def __init__(self, modules, config=None, transitions=None, log=print):
        self.modules = modules
        self.config = config if config is not None else MissionConfig()
        self.home = home_position(self.config)   # center of the start zone
        self.transitions = transitions if transitions is not None else TRANSITIONS
        check_transitions(self.transitions)
        self.log_function = log

        self.state = State.STANDBY
        self.previous_state = None
        self.state_entered_at = 0.0
        self.state_history = [State.STANDBY]

        # Mission memory (the "extended" part of the state machine).
        self.mission_start_time = None
        self.target_color = None
        self.start_requested = False
        self.preflight_started = False
        self.abort_requested = False
        self.cube_retrieved = False      # draft 2's "retrieved" flag
        self.heading_home = False        # True once Return starts: Land then means "at start"
        self.target_position = None      # from Search, used by Center on Cube
        self.pickup_attempts = 0
        self.nfc_attempts = 0
        self.nfc_message = None
        self.last_waypoint_sent = None
        self.centered_since = None       # when centering last came within tolerance
        self.last_pose = None
        self.landing_margin = None       # SYS-13: meters inside the start zone (negative = out)

        if self.config.target_color is not None:   # a target set in the config file
            self.target_color = CubeColor(self.config.target_color)
            self.modules.search.set_target(self.target_color)

    # -- the one call the run loop makes ----------------------------------

    def tick(self, now):
        """One hub cycle. Safe to call ~10 times a second."""
        pose = self.modules.pose_source.get_pose(now)
        self.last_pose = pose
        self.handle_commands(now)

        # Rules that apply from many states come first, every tick.
        if self.emergency_needed(now):
            self.change_state(State.EMERGENCY_LAND, "emergency", now)
        elif self.cube_was_dropped(now):
            self.handle_dropped_cube(now)

        behavior = getattr(self, "tick_" + self.state.name.lower(), None)
        event = None
        if behavior is not None:
            event = behavior(now, pose)
        if event is not None:
            self.follow_transition(event, now)

    # -- commands -----------------------------------------------------------

    def handle_commands(self, now):
        for command in self.modules.voice.get_commands(now):
            kind = command.get("kind")
            self.log(now, "command: " + str(command))
            if kind == "abort":
                self.abort_requested = True
            elif kind == "target":
                self.change_target(command.get("color"), now)
            elif kind == "avoid":
                self.modules.search.set_avoid(command.get("zones", []))
            elif kind == "start" and self.state == State.STANDBY:
                self.start_requested = True
            else:
                self.log(now, "ignored command (not valid in " + self.state.name + ")")

    def change_target(self, color, now):
        """A new target color from the leader (requirement VC-08: act right away)."""
        if color == self.target_color:
            return
        if self.cube_retrieved:
            # SUGGESTED (ask Isaac): carrying a cube already. Releasing it and
            # searching again needs a RELEASE state; until then, keep going home.
            self.log(now, "ignored new target " + str(color.value)
                     + ": already carrying the " + str(self.target_color.value) + " cube")
            return
        self.target_color = color
        self.modules.search.set_target(color)
        if self.state in RESTART_SEARCH_STATES:
            self.restart_search("target changed", now)

    def restart_search(self, reason, now):
        """Go (back) to Search: from the air directly, from the ground via Takeoff."""
        self.heading_home = False
        if self.state == State.PICKUP:
            self.modules.claw.send_open(now)   # it may be closing on the old cube
        if self.modules.flight.is_airborne():
            self.change_state(State.SEARCH, reason, now)
        else:
            self.change_state(State.TAKEOFF, reason, now)

    # -- rules that apply from many states ------------------------------------

    def emergency_needed(self, now):
        if self.state in NO_EMERGENCY_STATES:
            return False
        if self.abort_requested:
            return True
        if self.mission_start_time is not None:
            if now - self.mission_start_time >= self.config.time_limit_s:
                self.log(now, "mission time limit reached")
                return True
        return False

    def cube_was_dropped(self, now):
        if not self.cube_retrieved or self.state not in AFTER_PICKUP_STATES:
            return False
        return self.modules.claw.has_cube(now) is False

    def handle_dropped_cube(self, now):
        """Draft 2: any state after pickup --cube dropped--> Search."""
        self.cube_retrieved = False
        self.modules.search.forget_cube(self.target_color)  # it's not where it was
        self.restart_search("cube dropped", now)  # on the ground (Read NFC): via Takeoff

    # -- moving between states --------------------------------------------

    def follow_transition(self, event, now):
        next_state = self.transitions[self.state].get(event)
        if next_state is None:
            self.log(now, "event '" + event + "' has no transition from " + self.state.name)
            return
        self.change_state(next_state, event, now)

    def change_state(self, next_state, reason, now):
        self.log(now, self.state.name + " -> " + next_state.name + " (" + reason + ")")
        self.previous_state = self.state
        self.state = next_state
        self.state_entered_at = now
        self.state_history.append(next_state)
        self.last_waypoint_sent = None
        self.centered_since = None
        entry_action = getattr(self, "enter_" + next_state.name.lower(), None)
        if entry_action is not None:
            entry_action(now)

    def is_retry(self):
        """True if this entry is a retry (the state transitioned to itself)."""
        return self.previous_state == self.state

    def time_in_state(self, now):
        return now - self.state_entered_at

    def log(self, now, message):
        """One log line per decision. Becomes the Appendix B mission log."""
        if self.mission_start_time is None:
            stamp = "--"
        else:
            stamp = "%.1f" % (now - self.mission_start_time)
        self.log_function("[" + stamp + " s] " + message)

    # -- state behaviors: enter_<state> runs once, tick_<state> every tick --
    # Each tick_ returns an event name (see TRANSITIONS) or None to stay put.

    def tick_standby(self, now, pose):
        if self.abort_requested or self.target_color is None:
            return None
        if REQUIRE_START_COMMAND and not self.start_requested:
            return None
        if not self.preflight_started:
            self.modules.flight.prepare()
            self.modules.claw.send_open(now)  # start every mission with the claw open
            self.preflight_started = True
        status = self.modules.flight.preflight_status()
        if status == "READY":
            self.mission_start_time = now
            config = self.config
            self.log(now, "settings: field %.2f x %.2f m, start corner %s, time limit %.0f s"
                     % (config.field_width_m, config.field_length_m, config.start_corner,
                        config.time_limit_s))
            return "ready"
        if status == "FAILED":
            # SUGGESTED: arming can fail pre-arm checks. Stay on the ground,
            # say so, and wait for a new start command.
            self.log(now, "pre-flight failed (not armed); waiting for a new start command")
            self.start_requested = False
            self.preflight_started = False
        return None

    def enter_takeoff(self, now):
        self.modules.flight.takeoff(self.config.cruise_altitude_m)

    def tick_takeoff(self, now, pose):
        if not self.modules.flight.has_arrived():  # reached takeoff altitude
            return None
        if self.cube_retrieved:
            return "airborne_with_cube"
        return "airborne_without_cube"

    def tick_search(self, now, pose):
        detections = self.modules.camera.get_detections(now)
        result = self.modules.search.update(pose, detections, now)
        for search_event in result.events:
            color = "" if search_event.color is None else " " + str(search_event.color.value)
            self.log(now, "search: " + search_event.name + color)

        if result.status == SearchStatus.TARGET_LOCATED:
            self.target_position = result.target_pos
            return "cube_found"
        if result.status == SearchStatus.COVERAGE_COMPLETE:
            return "search_exhausted"
        if result.status == SearchStatus.HOLD:
            self.modules.flight.hold()
            self.last_waypoint_sent = None
            return None
        self.send_go_to(result.waypoint)
        return None

    def enter_center_on_cube(self, now):
        x, y, z = self.target_position
        self.send_go_to((x, y, self.config.centering_altitude_m))

    def tick_center_on_cube(self, now, pose):
        if self.time_in_state(now) > CENTER_TIMEOUT:
            return "cube_lost"
        return self.center_on(self.target_color, pose, now, "centered")

    def enter_land(self, now):
        self.modules.flight.land()

    def tick_land(self, now, pose):
        if not self.modules.flight.has_landed():
            return None
        if self.heading_home:
            self.check_landing_spot(now)
            return "landed_at_start"
        return "landed_at_cube"

    def enter_pickup(self, now):
        if not self.is_retry():
            self.pickup_attempts = 0
        self.pickup_attempts = self.pickup_attempts + 1
        self.log(now, "pickup attempt " + str(self.pickup_attempts))
        self.modules.claw.send_close(now)

    def tick_pickup(self, now, pose):
        claw_state = self.modules.claw.get_state(now)
        if claw_state == "CLOSED":
            self.cube_retrieved = True
            return "cube_retrieved"
        if claw_state == "FAULT":
            if self.pickup_attempts < PICKUP_MAX_ATTEMPTS:
                self.modules.claw.send_open(now)
                return "retry"
            return "grab_failed"
        return None

    def enter_read_nfc(self, now):
        if not self.is_retry():
            self.nfc_attempts = 0
        self.nfc_attempts = self.nfc_attempts + 1
        self.modules.payload.start_read(now)

    def tick_read_nfc(self, now, pose):
        result = self.modules.payload.get_result(now)
        if result is None:
            return None
        if result == "FAILED":
            retries_used = self.nfc_attempts - 1
            if retries_used < NFC_MAX_RETRIES:
                return "retry"
            self.log(now, "NFC: no tag after " + str(NFC_MAX_RETRIES) + " retries; continuing")
            return "nfc_done"
        self.nfc_message = result
        self.log(now, "NFC message: " + str(result))
        self.modules.payload.report_message(result)  # requirement: to the ground station
        return "nfc_done"

    def enter_return(self, now):
        self.heading_home = True
        self.send_go_to((self.home[0], self.home[1], self.config.cruise_altitude_m))

    def tick_return(self, now, pose):
        if self.modules.flight.has_arrived():
            return "arrived"
        return None

    def enter_center_on_start(self, now):
        self.send_go_to((self.home[0], self.home[1], self.config.centering_altitude_m))

    def tick_center_on_start(self, now, pose):
        if self.time_in_state(now) > CENTER_TIMEOUT:
            return "timeout"  # SUGGESTED: land anyway
        return self.center_on("start", pose, now, "centered")

    def enter_emergency_land(self, now):
        self.modules.flight.land()

    def tick_emergency_land(self, now, pose):
        if self.modules.flight.has_landed():
            return "landed"
        return None

    def enter_finish(self, now):
        if self.cube_retrieved:
            self.log(now, "mission finished with the cube")
        else:
            self.log(now, "mission finished without the cube")

    # -- helpers ----------------------------------------------------------

    def check_landing_spot(self, now):
        """SYS-13: is the whole drone inside the start zone? Logged as evidence."""
        pose = self.last_pose
        if pose is None:
            return
        self.landing_margin = start_zone_margin(self.config, pose.x, pose.y)
        if self.landing_margin >= 0:
            self.log(now, "landed inside the start zone (%.2f m to spare)" % self.landing_margin)
        else:
            self.log(now, "landed OUTSIDE the start zone (%.2f m over the line)"
                     % -self.landing_margin)

    def center_on(self, target, pose, now, done_event):
        """Nudge the drone over target using the camera's offset.

        Returns done_event once it has stayed within CENTER_TOLERANCE, hovering,
        for SETTLE_TIME (so the drone is level and the camera points down).
        """
        offset = self.modules.camera.get_offset(target, now)
        if offset is None:
            self.centered_since = None
            return None  # not visible this tick; the state's timeout decides
        dx, dy = offset
        if math.hypot(dx, dy) <= CENTER_TOLERANCE and self.modules.flight.has_arrived():
            if self.centered_since is None:
                self.centered_since = now
            if now - self.centered_since >= SETTLE_TIME:
                return done_event
            return None
        self.centered_since = None
        self.send_go_to((pose.x + dx, pose.y + dy, self.config.centering_altitude_m))
        return None

    def send_go_to(self, waypoint, min_change=0.05):
        """Send go_to only when the target really changes, not every tick."""
        if self.last_waypoint_sent is not None:
            moved = math.dist(waypoint, self.last_waypoint_sent)
            if moved < min_change:
                return
        self.modules.flight.go_to(waypoint[0], waypoint[1], waypoint[2])
        self.last_waypoint_sent = waypoint


# ----------------------------------------------------------------------
# Run loop (real time). Tests call hub.tick(now) directly instead.
# ----------------------------------------------------------------------


def run(hub, tick_hz=TICK_HZ, clock=time.monotonic, sleep=time.sleep, on_tick=None):
    """Tick the hub at a steady rate until the mission FINISHes.

    on_tick(hub, now), if given, runs after every tick (e.g. a live display).
    """
    period = 1.0 / tick_hz
    next_tick = clock()
    while hub.state != State.FINISH:
        now = clock()
        hub.tick(now)
        if on_tick is not None:
            on_tick(hub, now)
        next_tick = next_tick + period
        delay = next_tick - clock()
        if delay > 0:
            sleep(delay)
        else:
            next_tick = clock()  # running late: don't try to catch up
