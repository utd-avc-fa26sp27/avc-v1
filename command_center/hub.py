"""Command Center Hub: runs the mission as a state machine.

Every tick (~10 Hz) the hub:
    1. Reads the drone's pose and any new voice commands.
    2. Checks for ABORT first (kill command or mission time limit), so an
       abort is never delayed by a tick.
    3. Runs the current state's behavior. Only that state's modules are
       called, so the drone can't, say, search while picking up a cube.
    4. If the behavior reports an event, follows TRANSITIONS to the next
       state, logs the change, and runs that state's one-time entry action.

Style: Moore-style states (each state's behavior lives in one place) with
one-time entry actions. Transitions only move between states; they carry
no logic.

HOW TO CHANGE THE MISSION (e.g. after the FSM diagram):
    - Change an arrow:  edit TRANSITIONS.
    - Add a state:      add it to State, give it a row in TRANSITIONS, and
                        write enter_<state>() / tick_<state>() (both
                        optional: missing ones simply do nothing).
    - Change a number:  edit the settings below.
The hub checks the table on startup and refuses to run if a transition
points to a state that doesn't exist.

Everything marked PLACEHOLDER is a guess until the team decides.
"""

from __future__ import annotations

import time
from enum import Enum

from command_center.types import SearchStatus

# ----------------------------------------------------------------------
# Settings (PLACEHOLDERS until measured or decided)
# ----------------------------------------------------------------------

TICK_HZ = 10
MISSION_TIME_LIMIT = 7 * 60      # seconds (Rules doc: 7-minute limit)
TAKEOFF_ALTITUDE = 1.3           # meters
PICKUP_ALTITUDE = 0.3            # meters above the floor when grabbing a cube
HOME_POSITION = (0.5, 0.5)       # field frame, inside the start zone


# ----------------------------------------------------------------------
# States and transitions: the mission, as data
# ----------------------------------------------------------------------


class State(Enum):
    IDLE = "IDLE"
    TAKEOFF = "TAKEOFF"
    SEARCH = "SEARCH"
    APPROACH = "APPROACH"
    PICKUP = "PICKUP"
    RETURN = "RETURN"
    LAND = "LAND"
    DONE = "DONE"
    ABORT = "ABORT"


# In state X, event "y" moves the hub to state Z.  (PLACEHOLDER mission)
TRANSITIONS = {
    State.IDLE:     {"start": State.TAKEOFF},
    State.TAKEOFF:  {"airborne": State.SEARCH},
    State.SEARCH:   {"target_located": State.APPROACH,
                     "coverage_complete": State.RETURN},
    State.APPROACH: {"arrived": State.PICKUP},
    State.PICKUP:   {"claw_closed": State.RETURN,
                     "claw_failed": State.RETURN},
    State.RETURN:   {"arrived": State.LAND},
    State.LAND:     {"landed": State.DONE},
    State.ABORT:    {"landed": State.DONE},
    State.DONE:     {},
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
    """Every module the hub talks to, in one bundle.

    Real modules or fakes (see fakes.py) both work, as long as they have
    the methods the hub calls. Those calls are the DRAFT contracts:

      search      SnakePlanner: set_target, set_avoid, update  (real)
      pose_source get_pose(now) -> Pose
      camera      get_detections(now) -> list of Detection (field frame)
      voice       get_commands(now) -> list of dicts, e.g.
                    {"kind": "start"} / {"kind": "abort"}
                    {"kind": "target", "color": "yellow"}
                    {"kind": "avoid", "zones": [(x0, y0, x1, y1), ...]}
      flight      takeoff(altitude), go_to(x, y, z), hold(), land()
                  is_airborne(), has_arrived(), has_landed()
                  All commands return right away; the hub checks progress
                  on later ticks.
      claw        send_open(now), send_close(now), get_state(now) ->
                    "OPEN" | "CLOSED" | "MOVING" | "FAULT"
    """

    def __init__(self, search, pose_source, camera, voice, flight, claw):
        self.search = search
        self.pose_source = pose_source
        self.camera = camera
        self.voice = voice
        self.flight = flight
        self.claw = claw


# ----------------------------------------------------------------------
# The hub
# ----------------------------------------------------------------------


class Hub:
    def __init__(self, modules, transitions=None, log=print):
        self.modules = modules
        self.transitions = transitions if transitions is not None else TRANSITIONS
        check_transitions(self.transitions)
        self.log_function = log

        self.state = State.IDLE
        self.mission_start_time = None   # set when the mission starts
        self.abort_requested = False
        self.target_position = None      # from Search, used by APPROACH
        self.last_waypoint_sent = None   # so go_to isn't re-sent every tick
        self.state_history = [State.IDLE]

    # -- the one call the run loop makes ----------------------------------

    def tick(self, now):
        """One hub cycle. Safe to call ~10 times a second."""
        pose = self.modules.pose_source.get_pose(now)
        self.handle_commands(now)

        # Abort comes first, every tick, from any state.
        if self.should_abort(now):
            self.change_state(State.ABORT, "abort", now)

        behavior = getattr(self, "tick_" + self.state.name.lower(), None)
        event = None
        if behavior is not None:
            event = behavior(now, pose)
        if event is not None:
            self.follow_transition(event, now)

    # -- commands and abort -----------------------------------------------

    def handle_commands(self, now):
        for command in self.modules.voice.get_commands(now):
            kind = command.get("kind")
            self.log(now, "command: " + str(command))
            if kind == "abort":
                self.abort_requested = True
            elif kind == "start" and self.state == State.IDLE and not self.abort_requested:
                self.mission_start_time = now
                self.follow_transition("start", now)
            elif kind == "target":
                self.modules.search.set_target(command.get("color"))
            elif kind == "avoid":
                self.modules.search.set_avoid(command.get("zones", []))
            else:
                self.log(now, "ignored command (not valid in " + self.state.name + ")")

    def should_abort(self, now):
        if self.state in (State.ABORT, State.DONE, State.IDLE):
            return False
        if self.abort_requested:
            return True
        if self.mission_start_time is not None:
            if now - self.mission_start_time >= MISSION_TIME_LIMIT:
                self.log(now, "mission time limit reached")
                return True
        return False

    # -- moving between states --------------------------------------------

    def follow_transition(self, event, now):
        next_state = self.transitions[self.state].get(event)
        if next_state is None:
            # Not an error: the event just doesn't apply here. Logged so a
            # missing arrow in TRANSITIONS is easy to spot.
            self.log(now, "event '" + event + "' has no transition from " + self.state.name)
            return
        self.change_state(next_state, event, now)

    def change_state(self, next_state, reason, now):
        self.log(now, self.state.name + " -> " + next_state.name + " (" + reason + ")")
        self.state = next_state
        self.state_history.append(next_state)
        self.last_waypoint_sent = None
        entry_action = getattr(self, "enter_" + next_state.name.lower(), None)
        if entry_action is not None:
            entry_action(now)

    def log(self, now, message):
        """One log line per decision. Becomes the Appendix B mission log."""
        if self.mission_start_time is None:
            stamp = "--"
        else:
            stamp = "%.1f" % (now - self.mission_start_time)
        self.log_function("[" + stamp + " s] " + message)

    # -- state behaviors: enter_<state> runs once, tick_<state> every tick --
    # Each tick_ returns an event name (see TRANSITIONS) or None to stay put.

    def enter_takeoff(self, now):
        self.modules.flight.takeoff(TAKEOFF_ALTITUDE)

    def tick_takeoff(self, now, pose):
        if self.modules.flight.is_airborne():
            return "airborne"
        return None

    def tick_search(self, now, pose):
        detections = self.modules.camera.get_detections(now)
        result = self.modules.search.update(pose, detections, now)
        for search_event in result.events:
            self.log(now, "search: " + search_event.name
                     + ("" if search_event.color is None else " " + str(search_event.color.value)))

        if result.status == SearchStatus.TARGET_LOCATED:
            self.target_position = result.target_pos
            return "target_located"
        if result.status == SearchStatus.COVERAGE_COMPLETE:
            return "coverage_complete"
        if result.status == SearchStatus.HOLD:
            self.modules.flight.hold()
            self.last_waypoint_sent = None
            return None
        self.send_go_to(result.waypoint)
        return None

    def enter_approach(self, now):
        x, y, z = self.target_position
        self.send_go_to((x, y, z + PICKUP_ALTITUDE))

    def tick_approach(self, now, pose):
        if self.modules.flight.has_arrived():
            return "arrived"
        return None

    def enter_pickup(self, now):
        self.modules.flight.hold()
        self.modules.claw.send_close(now)

    def tick_pickup(self, now, pose):
        claw_state = self.modules.claw.get_state(now)
        if claw_state == "CLOSED":
            return "claw_closed"
        if claw_state == "FAULT":
            return "claw_failed"
        return None

    def enter_return(self, now):
        self.send_go_to((HOME_POSITION[0], HOME_POSITION[1], TAKEOFF_ALTITUDE))

    def tick_return(self, now, pose):
        if self.modules.flight.has_arrived():
            return "arrived"
        return None

    def enter_land(self, now):
        self.modules.flight.land()

    def tick_land(self, now, pose):
        if self.modules.flight.has_landed():
            return "landed"
        return None

    def enter_abort(self, now):
        # PLACEHOLDER: land where we are. The team may prefer return-then-land.
        self.modules.flight.land()

    def tick_abort(self, now, pose):
        return self.tick_land(now, pose)

    # -- helpers ----------------------------------------------------------

    def send_go_to(self, waypoint):
        """Send go_to only when the waypoint changes, not every tick."""
        if waypoint != self.last_waypoint_sent:
            self.modules.flight.go_to(waypoint[0], waypoint[1], waypoint[2])
            self.last_waypoint_sent = waypoint


# ----------------------------------------------------------------------
# Run loop (real time). Tests call hub.tick(now) directly instead.
# ----------------------------------------------------------------------


def run(hub, tick_hz=TICK_HZ, clock=time.monotonic, sleep=time.sleep):
    """Tick the hub at a steady rate until the mission is DONE."""
    period = 1.0 / tick_hz
    next_tick = clock()
    while hub.state != State.DONE:
        hub.tick(clock())
        next_tick = next_tick + period
        delay = next_tick - clock()
        if delay > 0:
            sleep(delay)
        else:
            next_tick = clock()  # running late: don't try to catch up