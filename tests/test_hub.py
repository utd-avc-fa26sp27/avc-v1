"""Tests for command_center/hub.py: whole missions flown on fakes.

The real Search module is used; everything else is a fake from fakes.py.
Run from the repo root:  python -m pytest -v
"""

import pytest

from command_center.fakes import FakeCamera, FakeClaw, FakeFlight, FakeVoice
from command_center.hub import (
    MISSION_TIME_LIMIT,
    TRANSITIONS,
    Hub,
    Modules,
    State,
    check_transitions,
)
from command_center.types import CubeColor
from search.snake_planner import SnakePlanner

FIELD_SIZE = 13.716
TICK = 0.1

START = (0.0, {"kind": "start"})
TARGET_YELLOW = (0.0, {"kind": "target", "color": CubeColor.YELLOW})


class SearchSpy:
    """Wraps the real planner and records which hub state each update ran in."""

    def __init__(self, planner):
        self.planner = planner
        self.hub = None
        self.states_during_update = []

    def set_target(self, color):
        self.planner.set_target(color)

    def set_avoid(self, zones):
        self.planner.set_avoid(zones)

    def update(self, pose, detections, now):
        self.states_during_update.append(self.hub.state)
        return self.planner.update(pose, detections, now)


def build(script, cubes=(), claw=None, speed=1.0):
    """A hub wired to fakes plus the real Search. Returns (hub, flight, spy, log)."""
    flight = FakeFlight(speed=speed)
    planner = SnakePlanner(FIELD_SIZE, FIELD_SIZE, 1.3, 2.0, 1.0)
    spy = SearchSpy(planner)
    modules = Modules(
        search=spy,
        pose_source=flight,
        camera=FakeCamera(flight, cubes),
        voice=FakeVoice(script),
        flight=flight,
        claw=claw if claw is not None else FakeClaw(),
    )
    log_lines = []
    hub = Hub(modules, log=log_lines.append)
    spy.hub = hub
    return hub, flight, spy, log_lines


def run_mission(hub, max_seconds=900.0):
    """Tick every 0.1 s until DONE. Returns the time it ended."""
    now = 0.0
    while hub.state != State.DONE:
        hub.tick(now)
        now = round(now + TICK, 6)
        if now > max_seconds:
            raise AssertionError("mission never finished; stuck in " + hub.state.name)
    return now


# ----------------------------------------------------------------------
# Whole missions
# ----------------------------------------------------------------------


def test_full_mission_finds_picks_up_and_returns():
    hub, flight, spy, log = build([TARGET_YELLOW, START], cubes=[(CubeColor.YELLOW, 9.5, 7.0)])
    run_mission(hub)

    assert hub.state_history == [
        State.IDLE, State.TAKEOFF, State.SEARCH, State.APPROACH,
        State.PICKUP, State.RETURN, State.LAND, State.DONE,
    ]
    assert flight.has_landed()
    assert abs(flight.x - 0.5) < 0.2 and abs(flight.y - 0.5) < 0.2  # back home


def test_no_target_found_sweeps_then_returns():
    hub, flight, spy, log = build([TARGET_YELLOW, START], cubes=[])
    run_mission(hub)
    assert State.APPROACH not in hub.state_history
    assert hub.state_history[-4:] == [State.SEARCH, State.RETURN, State.LAND, State.DONE]


def test_claw_failure_still_returns_home():
    hub, flight, spy, log = build(
        [TARGET_YELLOW, START], cubes=[(CubeColor.YELLOW, 4.0, 1.0)], claw=FakeClaw(broken=True)
    )
    run_mission(hub)
    assert State.PICKUP in hub.state_history
    assert hub.state_history[-3:] == [State.RETURN, State.LAND, State.DONE]
    joined = "\n".join(log)
    assert "claw_failed" in joined


def test_nothing_happens_before_start():
    hub, flight, spy, log = build([])
    for step in range(50):
        hub.tick(step * TICK)
    assert hub.state == State.IDLE
    assert flight.commands_received == []


# ----------------------------------------------------------------------
# Isaac's concern: one mode at a time
# ----------------------------------------------------------------------


def test_search_only_runs_in_search_state():
    hub, flight, spy, log = build([TARGET_YELLOW, START], cubes=[(CubeColor.YELLOW, 9.5, 7.0)])
    run_mission(hub)
    assert len(spy.states_during_update) > 0
    for state in spy.states_during_update:
        assert state == State.SEARCH


def test_go_to_is_not_resent_every_tick():
    hub, flight, spy, log = build([TARGET_YELLOW, START], cubes=[])
    run_mission(hub)
    go_to_count = 0
    for command in flight.commands_received:
        if command[0] == "go_to":
            go_to_count = go_to_count + 1
    # About one per waypoint, not one per tick (a mission is ~1000 ticks).
    assert go_to_count < 50


# ----------------------------------------------------------------------
# Abort: always wins, from any state, the same tick
# ----------------------------------------------------------------------


def test_abort_command_mid_search_lands_immediately():
    abort_at = 20.0
    hub, flight, spy, log = build([TARGET_YELLOW, START, (abort_at, {"kind": "abort"})], cubes=[])
    now = 0.0
    while now < abort_at:
        hub.tick(now)
        now = round(now + TICK, 6)
    assert hub.state == State.SEARCH

    hub.tick(now)  # the abort arrives on this tick...
    assert hub.state == State.ABORT  # ...and takes effect on this same tick
    assert flight.commands_received[-1] == ("land",)

    run_mission(hub)
    assert hub.state_history[-2:] == [State.ABORT, State.DONE]


def test_time_limit_aborts_the_mission():
    # A slow drone can't finish the sweep within the time limit.
    hub, flight, spy, log = build([TARGET_YELLOW, START], cubes=[], speed=0.2)
    run_mission(hub, max_seconds=MISSION_TIME_LIMIT + 120)
    assert State.ABORT in hub.state_history
    assert "mission time limit reached" in "\n".join(log)


def test_abort_before_start_prevents_takeoff():
    hub, flight, spy, log = build([(0.0, {"kind": "abort"}), (1.0, {"kind": "start"})])
    for step in range(30):
        hub.tick(step * TICK)
    assert hub.state == State.IDLE
    assert flight.commands_received == []


# ----------------------------------------------------------------------
# Voice commands reach Search
# ----------------------------------------------------------------------


def test_avoid_command_mid_mission_reaches_search():
    zone = (5.0, 4.0, 8.0, 6.0)
    hub, flight, spy, log = build([TARGET_YELLOW, START, (10.0, {"kind": "avoid", "zones": [zone]})])
    now = 0.0
    while now <= 10.5:
        hub.tick(now)
        now = round(now + TICK, 6)
    assert spy.planner.avoid_zones == [zone]


def test_target_command_reaches_search():
    hub, flight, spy, log = build([(0.0, {"kind": "target", "color": CubeColor.RED})])
    hub.tick(0.0)
    assert spy.planner.target_color == CubeColor.RED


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
    broken[State.SEARCH]["target_located"] = "APROACH"  # typo: a string, not a State
    with pytest.raises(ValueError):
        check_transitions(broken)


def test_missing_state_row_is_caught():
    broken = copy_of_transitions()
    del broken[State.PICKUP]
    with pytest.raises(ValueError):
        build_hub_with(broken)


def build_hub_with(transitions):
    flight = FakeFlight()
    modules = Modules(
        search=SnakePlanner(FIELD_SIZE, FIELD_SIZE, 1.3, 2.0, 1.0),
        pose_source=flight,
        camera=FakeCamera(flight),
        voice=FakeVoice(),
        flight=flight,
        claw=FakeClaw(),
    )
    return Hub(modules, transitions=transitions, log=lambda line: None)


def test_changed_transition_changes_the_mission():
    """Example of a future team decision: after pickup, land in place instead
    of flying home. One edit to the table, nothing else."""
    changed = copy_of_transitions()
    changed[State.PICKUP]["claw_closed"] = State.LAND
    hub, flight, spy, log = build([TARGET_YELLOW, START], cubes=[(CubeColor.YELLOW, 9.5, 7.0)])
    hub.transitions = changed
    run_mission(hub)
    assert hub.state_history[-4:] == [State.APPROACH, State.PICKUP, State.LAND, State.DONE]


def test_event_with_no_transition_is_logged_not_fatal():
    hub, flight, spy, log = build([])
    hub.follow_transition("made_up_event", 0.0)
    assert hub.state == State.IDLE
    assert "has no transition" in "\n".join(log)