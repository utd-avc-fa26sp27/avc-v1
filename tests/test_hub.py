"""Tests for command_center/hub.py: whole missions flown on fakes.

Follows Isaac's FSM draft 2. The real Search module is used; everything
else is a fake from fakes.py. Run from the repo root:  python -m pytest -v
"""

import pytest

from command_center.fakes import FakeCamera, FakeClaw, FakeFlight, FakePayload, FakeVoice
from command_center.hub import (
    NFC_MAX_RETRIES,
    PICKUP_MAX_ATTEMPTS,
    SETTLE_TIME,
    TRANSITIONS,
    Hub,
    Modules,
    State,
    check_transitions,
)
from command_center.mission_config import MissionConfig, home_position
from command_center.mission_setup import build_search
from command_center.types import CubeColor

TICK = 0.1
STANDARD = MissionConfig()
HOME = home_position(STANDARD)            # center of the start zone

YELLOW_CUBE = (CubeColor.YELLOW, 9.5, 7.0)
TARGET_YELLOW = (0.0, {"kind": "target", "color": CubeColor.YELLOW})
START = (0.0, {"kind": "start"})

# The whole happy path, per draft 2.
SUCCESSFUL_MISSION = [
    State.STANDBY, State.TAKEOFF, State.SEARCH, State.CENTER_ON_CUBE, State.LAND,
    State.PICKUP, State.READ_NFC, State.TAKEOFF, State.RETURN, State.CENTER_ON_START,
    State.LAND, State.FINISH,
]


class SearchSpy:
    """Wraps the real planner and records which hub state each update ran in."""

    def __init__(self, planner):
        self.planner = planner
        self.hub = None
        self.states_during_update = []
        self.forgotten = []

    def set_target(self, color):
        self.planner.set_target(color)

    def set_avoid(self, zones):
        self.planner.set_avoid(zones)

    def forget_cube(self, color):
        self.forgotten.append(color)
        self.planner.forget_cube(color)

    def update(self, pose, detections, now):
        self.states_during_update.append(self.hub.state)
        return self.planner.update(pose, detections, now)


class Mission:
    """A hub wired to fakes plus the real Search, with handy accessors."""

    def __init__(self, script=(TARGET_YELLOW, START), cubes=(YELLOW_CUBE,), flight=None,
                 claw=None, payload=None, config=STANDARD):
        self.flight = flight if flight is not None else FakeFlight()
        self.claw = claw if claw is not None else FakeClaw()
        self.payload = payload if payload is not None else FakePayload()
        self.search = SearchSpy(build_search(config))
        modules = Modules(
            search=self.search,
            pose_source=self.flight,
            camera=FakeCamera(self.flight, cubes, home=home_position(config)),
            voice=FakeVoice(script),
            flight=self.flight,
            claw=self.claw,
            payload=self.payload,
        )
        self.log_lines = []
        self.hub = Hub(modules, config, log=self.log_lines.append)
        self.search.hub = self.hub
        self.now = 0.0

    def tick(self):
        self.hub.tick(self.now)
        self.now = round(self.now + TICK, 6)

    def run_until(self, state, max_seconds=900.0):
        while self.hub.state != state:
            self.tick()
            if self.now > max_seconds:
                raise AssertionError("never reached " + state.name + "; stuck in "
                                     + self.hub.state.name)

    def say(self, command):
        """The leader says something right now (queued for the next tick)."""
        self.hub.modules.voice.pending.append((self.now, command))

    def run_to_finish(self, max_seconds=900.0):
        self.run_until(State.FINISH, max_seconds)

    def history(self):
        return self.hub.state_history

    def log(self):
        return "\n".join(self.log_lines)

    def count(self, state):
        total = 0
        for visited in self.history():
            if visited == state:
                total = total + 1
        return total


# ----------------------------------------------------------------------
# Whole missions (draft 2)
# ----------------------------------------------------------------------


def test_full_mission_follows_draft_2():
    mission = Mission()
    mission.run_to_finish()
    assert mission.history() == SUCCESSFUL_MISSION
    assert mission.hub.cube_retrieved
    assert mission.flight.has_landed()
    assert abs(mission.flight.x - HOME[0]) < 0.2 and abs(mission.flight.y - HOME[1]) < 0.2
    assert "NFC message: DELIVER TO START" in mission.log()


def test_takeoff_and_land_each_route_two_ways_using_the_retrieved_flag():
    mission = Mission()
    mission.run_to_finish()
    log = mission.log()
    assert "TAKEOFF -> SEARCH (airborne_without_cube)" in log
    assert "TAKEOFF -> RETURN (airborne_with_cube)" in log
    assert "LAND -> PICKUP (landed_at_cube)" in log
    assert "LAND -> FINISH (landed_at_start)" in log


def test_no_cube_found_searches_then_goes_home():
    mission = Mission(cubes=())
    mission.run_to_finish()
    assert State.CENTER_ON_CUBE not in mission.history()
    assert mission.history()[-5:] == [
        State.SEARCH, State.RETURN, State.CENTER_ON_START, State.LAND, State.FINISH,
    ]
    assert "finished without the cube" in mission.log()


def test_search_only_runs_in_search_state():
    mission = Mission()
    mission.run_to_finish()
    assert len(mission.search.states_during_update) > 0
    for state in mission.search.states_during_update:
        assert state == State.SEARCH


def test_go_to_is_not_resent_every_tick():
    mission = Mission(cubes=())
    mission.run_to_finish()
    go_to_count = 0
    for command in mission.flight.commands_received:
        if command[0] == "go_to":
            go_to_count = go_to_count + 1
    assert go_to_count < 60  # ~ one per waypoint, not one per tick


# ----------------------------------------------------------------------
# Standby: what it takes to launch
# ----------------------------------------------------------------------


def test_color_alone_does_not_launch():
    mission = Mission(script=[TARGET_YELLOW])
    for step in range(50):
        mission.tick()
    assert mission.hub.state == State.STANDBY
    assert mission.flight.commands_received == []


def test_start_without_color_does_not_launch():
    mission = Mission(script=[START])
    for step in range(50):
        mission.tick()
    assert mission.hub.state == State.STANDBY


def test_failed_arming_stays_on_the_ground_and_says_so():
    mission = Mission(flight=FakeFlight(arm_fails=True))
    for step in range(50):
        mission.tick()
    assert mission.hub.state == State.STANDBY
    assert ("takeoff", 1.3) not in mission.flight.commands_received
    assert "pre-flight failed" in mission.log()


def test_abort_before_launch_prevents_takeoff():
    mission = Mission(script=[(0.0, {"kind": "abort"}), TARGET_YELLOW, (1.0, {"kind": "start"})])
    for step in range(50):
        mission.tick()
    assert mission.hub.state == State.STANDBY


# ----------------------------------------------------------------------
# Retries (self-transitions) and their limits
# ----------------------------------------------------------------------


def test_pickup_retries_then_succeeds():
    mission = Mission(claw=FakeClaw(failed_closes=1))
    mission.run_to_finish()
    assert mission.count(State.PICKUP) == 2
    assert "PICKUP -> PICKUP (retry)" in mission.log()
    assert mission.hub.cube_retrieved


def test_pickup_gives_up_after_max_attempts_and_searches_again():
    mission = Mission(claw=FakeClaw(failed_closes=PICKUP_MAX_ATTEMPTS))
    mission.run_until(State.SEARCH)          # first search
    mission.run_until(State.PICKUP)
    mission.run_until(State.TAKEOFF)         # gave up
    assert mission.claw.close_attempts == PICKUP_MAX_ATTEMPTS
    assert "PICKUP -> TAKEOFF (grab_failed)" in mission.log()
    mission.run_until(State.SEARCH)          # not retrieved, so back to Search
    mission.run_to_finish()                  # 4th close works; Search remembered the cube
    assert mission.hub.cube_retrieved


def test_decoded_message_is_sent_to_the_ground_station():
    mission = Mission(payload=FakePayload(message="CUBE 7"))
    mission.run_to_finish()
    assert mission.payload.reported == ["CUBE 7"]


def test_claw_is_opened_during_preflight():
    mission = Mission()
    mission.run_until(State.TAKEOFF)
    assert mission.claw.state in ("OPEN", "MOVING")
    assert mission.claw.moving_to == "OPEN"


def test_nfc_retries_then_reads():
    mission = Mission(payload=FakePayload(failed_reads=2))
    mission.run_to_finish()
    assert mission.count(State.READ_NFC) == 3
    assert "NFC message" in mission.log()


def test_nfc_continues_after_three_retries():
    mission = Mission(payload=FakePayload(failed_reads=10))
    mission.run_to_finish()
    assert mission.payload.attempts == 1 + NFC_MAX_RETRIES
    assert mission.payload.reported == []  # nothing decoded, nothing sent
    assert "no tag after" in mission.log()
    assert mission.history()[-1] == State.FINISH  # still flies home


# ----------------------------------------------------------------------
# From many states: emergency and dropped cube
# ----------------------------------------------------------------------


def test_abort_mid_search_lands_on_the_same_tick():
    mission = Mission(cubes=(), script=[TARGET_YELLOW, START, (20.0, {"kind": "abort"})])
    while mission.now < 20.0:
        mission.tick()
    assert mission.hub.state == State.SEARCH
    mission.tick()                            # the abort arrives on this tick...
    assert mission.hub.state == State.EMERGENCY_LAND   # ...and acts on it
    assert mission.flight.commands_received[-1] == ("land",)
    mission.run_to_finish()
    assert mission.history()[-2:] == [State.EMERGENCY_LAND, State.FINISH]


def test_time_limit_triggers_emergency_land():
    mission = Mission(cubes=(), flight=FakeFlight(speed=0.2))  # too slow to finish
    mission.run_to_finish(max_seconds=STANDARD.time_limit_s + 120)
    assert State.EMERGENCY_LAND in mission.history()
    assert "mission time limit reached" in mission.log()


def test_dropped_cube_on_the_way_home_goes_back_to_search():
    mission = Mission()
    mission.run_until(State.RETURN)
    mission.claw.drop_at = mission.now + 1.0     # it falls out a second later
    mission.run_until(State.SEARCH)
    assert "RETURN -> SEARCH (cube dropped)" in mission.log()
    assert not mission.hub.cube_retrieved
    assert mission.search.forgotten == [CubeColor.YELLOW]  # old spot is no longer true


def test_dropped_cube_on_the_ground_takes_off_before_searching():
    mission = Mission()
    mission.run_until(State.READ_NFC)
    mission.claw.drop_at = mission.now
    mission.tick()
    assert mission.hub.state == State.TAKEOFF
    assert "READ_NFC -> TAKEOFF (cube dropped)" in mission.log()


# ----------------------------------------------------------------------
# Mission settings from the config (SYS-16)
# ----------------------------------------------------------------------


def config_with(**changes):
    values = dict(STANDARD.__dict__)
    values.update(changes)
    return MissionConfig(**values)


def test_time_limit_comes_from_the_config():
    mission = Mission(cubes=(), config=config_with(time_limit_s=30))
    mission.run_until(State.EMERGENCY_LAND)
    assert mission.now - mission.hub.mission_start_time == pytest.approx(30.0, abs=0.2)
    assert "time limit 30 s" in mission.log()


def test_drone_lands_in_the_center_of_the_start_zone():
    mission = Mission()
    mission.run_to_finish()
    assert HOME == pytest.approx((0.762, 0.762))
    assert (mission.flight.x, mission.flight.y) == pytest.approx(HOME, abs=0.2)


def test_bigger_start_zone_moves_home():
    config = config_with(start_zone_m=3.0)
    mission = Mission(config=config)
    mission.run_to_finish()
    assert (mission.flight.x, mission.flight.y) == pytest.approx((1.5, 1.5), abs=0.2)


def test_altitudes_come_from_the_config():
    mission = Mission(config=config_with(cruise_altitude_m=2.0, centering_altitude_m=0.8))
    mission.run_until(State.LAND)
    assert ("takeoff", 2.0) in mission.flight.commands_received
    centering_heights = [command[3] for command in mission.flight.commands_received
                         if command[0] == "go_to" and command[3] == 0.8]
    assert len(centering_heights) > 0


def test_target_from_the_config_needs_only_a_start_command():
    mission = Mission(script=[START], config=config_with(target_color="yellow"))
    mission.run_to_finish()
    assert mission.hub.target_color == CubeColor.YELLOW
    assert mission.hub.cube_retrieved


# ----------------------------------------------------------------------
# Landing fully inside the start zone (SYS-13) and settling first
# ----------------------------------------------------------------------


def log_time(mission, text):
    """Mission time (s) of the first log line containing text."""
    for line in mission.log_lines:
        if text in line:
            return float(line[1:line.index(" s]")])
    raise AssertionError("not in the log: " + text)


def test_landing_inside_the_start_zone_is_checked_and_logged():
    mission = Mission()
    mission.run_to_finish()
    assert mission.hub.landing_margin > 0.3          # near the center: ~0.46 m to spare
    assert "landed inside the start zone" in mission.log()


def test_landing_outside_the_start_zone_is_logged():
    """The camera sees the start marker in the wrong place, so the drone lands off the zone."""
    flight = FakeFlight()
    mission = Mission(flight=flight)
    mission.hub.modules.camera.home = (1.5, 0.762)   # marker misplaced near the edge
    mission.run_to_finish()
    assert mission.hub.landing_margin < 0
    assert "landed OUTSIDE the start zone" in mission.log()


def test_no_landing_check_after_an_emergency():
    mission = Mission(cubes=(), script=[TARGET_YELLOW, START, (20.0, {"kind": "abort"})])
    mission.run_to_finish()
    assert mission.hub.landing_margin is None


def test_hovers_centered_before_landing_at_start():
    mission = Mission()
    mission.run_to_finish()
    arrived = log_time(mission, "RETURN -> CENTER_ON_START")
    landing = log_time(mission, "CENTER_ON_START -> LAND")
    assert landing - arrived >= SETTLE_TIME


def test_hovers_centered_before_landing_on_the_cube():
    mission = Mission()
    mission.run_to_finish()
    centering = log_time(mission, "SEARCH -> CENTER_ON_CUBE")
    landing = log_time(mission, "CENTER_ON_CUBE -> LAND")
    assert landing - centering >= SETTLE_TIME


# ----------------------------------------------------------------------
# Voice commands reach Search
# ----------------------------------------------------------------------


def test_avoid_command_mid_mission_reaches_search():
    zone = (5.0, 4.0, 8.0, 6.0)
    mission = Mission(script=[TARGET_YELLOW, START, (10.0, {"kind": "avoid", "zones": [zone]})])
    while mission.now <= 10.5:
        mission.tick()
    assert mission.search.planner.avoid_zones == [zone]


def test_target_command_reaches_search():
    mission = Mission(script=[(0.0, {"kind": "target", "color": CubeColor.RED})])
    mission.tick()
    assert mission.search.planner.target_color == CubeColor.RED


# ----------------------------------------------------------------------
# Target changes mid-mission (VC-08)
# ----------------------------------------------------------------------

RED_CUBE = (CubeColor.RED, 4.0, 10.0)
TARGET_RED = {"kind": "target", "color": CubeColor.RED}


def test_new_target_while_centering_goes_back_to_search_and_gets_it():
    mission = Mission(cubes=(YELLOW_CUBE, RED_CUBE))
    mission.run_until(State.CENTER_ON_CUBE)
    mission.say(TARGET_RED)
    mission.tick()
    assert mission.hub.state == State.SEARCH
    assert "CENTER_ON_CUBE -> SEARCH (target changed)" in mission.log()

    mission.run_to_finish()
    assert mission.hub.target_color == CubeColor.RED
    assert mission.hub.cube_retrieved


def test_new_target_during_pickup_opens_the_claw_and_takes_off():
    mission = Mission(cubes=(YELLOW_CUBE, RED_CUBE))
    mission.run_until(State.PICKUP)
    mission.say(TARGET_RED)
    mission.tick()
    assert mission.hub.state == State.TAKEOFF
    assert mission.claw.get_state(mission.now) in ("MOVING", "OPEN")   # letting go
    assert not mission.hub.cube_retrieved


def test_new_target_after_pickup_is_ignored_and_logged():
    """SUGGESTED until Isaac decides on a RELEASE state."""
    mission = Mission(cubes=(YELLOW_CUBE, RED_CUBE))
    mission.run_until(State.RETURN)
    mission.say(TARGET_RED)
    mission.run_to_finish()
    assert mission.hub.target_color == CubeColor.YELLOW
    assert "already carrying the yellow cube" in mission.log()
    assert mission.history()[-4:] == [State.RETURN, State.CENTER_ON_START, State.LAND, State.FINISH]


def test_repeating_the_same_target_changes_nothing():
    mission = Mission()
    mission.run_until(State.CENTER_ON_CUBE)
    mission.say({"kind": "target", "color": CubeColor.YELLOW})
    mission.tick()
    assert mission.hub.state == State.CENTER_ON_CUBE


# ----------------------------------------------------------------------
# The transition table: easy to change, hard to break
# ----------------------------------------------------------------------


def copy_of_transitions():
    copied = {}
    for state in TRANSITIONS:
        copied[state] = dict(TRANSITIONS[state])
    return copied


def test_shipped_transitions_are_valid():
    check_transitions(TRANSITIONS)


def test_transition_to_a_misspelled_state_is_caught():
    broken = copy_of_transitions()
    broken[State.SEARCH]["cube_found"] = "CENTER_ON_CUEB"  # typo: a string, not a State
    with pytest.raises(ValueError):
        check_transitions(broken)


def test_missing_state_row_is_caught():
    broken = copy_of_transitions()
    del broken[State.READ_NFC]
    with pytest.raises(ValueError):
        check_transitions(broken)


def test_changed_transition_changes_the_mission():
    """Example future decision: skip the NFC read entirely. One table edit."""
    changed = copy_of_transitions()
    changed[State.PICKUP]["cube_retrieved"] = State.TAKEOFF
    mission = Mission()
    mission.hub.transitions = changed
    mission.run_to_finish()
    assert State.READ_NFC not in mission.history()
    assert mission.history()[-1] == State.FINISH


def test_event_with_no_transition_is_logged_not_fatal():
    mission = Mission(script=[])
    mission.hub.follow_transition("made_up_event", 0.0)
    assert mission.hub.state == State.STANDBY
    assert "has no transition" in mission.log()
