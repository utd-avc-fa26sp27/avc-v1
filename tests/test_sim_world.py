"""Tests for the simulated world: real adapters on pretend hardware, kept consistent."""

import pytest

from command_center.fakes import FakeVoice
from command_center.hub import Hub, State
from command_center.mission_config import MissionConfig, home_position
from command_center.mission_setup import build_search
from command_center.types import CubeColor
from sim.world import SimWorld

YELLOW = (CubeColor.YELLOW, 9.5, 7.0)
RED = (CubeColor.RED, 3.0, 4.0)
GO_YELLOW = [(0.0, {"kind": "target", "color": CubeColor.YELLOW}), (0.0, {"kind": "start"})]


def fly(cubes=(YELLOW, RED), script=GO_YELLOW, message="CUBE 7", until=State.FINISH):
    config = MissionConfig()
    lines = []
    world = SimWorld(config, cubes, model=None, nfc_message=message, log=lines.append)
    hub = Hub(world.modules(build_search(config), FakeVoice(script)), config, log=lines.append)
    now = 0.0
    while hub.state != until and now < 900:
        hub.tick(now)
        world.update(now)
        now = round(now + 0.1, 6)
    return hub, world, lines


# -- a whole mission through the real adapters ------------------------------------------


def test_whole_mission_reads_the_message_and_brings_the_cube_home():
    hub, world, lines = fly()
    assert hub.state == State.FINISH
    assert hub.nfc_message == "CUBE 7"                       # NFC adapter + simulated reader
    assert world.payload.reported == ["CUBE 7"]
    assert world.claw_board.commands_received == ["open", "close"]   # real packets
    assert world.carried is not None and world.carried.color == CubeColor.YELLOW
    home = home_position(MissionConfig())
    assert (world.carried.x, world.carried.y) == pytest.approx(home, abs=0.3)   # it came home
    assert "landed inside the start zone" in "\n".join(lines)


def test_the_carried_cube_is_no_longer_on_the_floor():
    hub, world, lines = fly()
    floor_colors = [color for color, x, y in world.camera_view.cubes]
    assert CubeColor.YELLOW not in floor_colors
    assert CubeColor.RED in floor_colors


def run_world(world, start, end):
    """Update the world every 0.1 s, like the mission loop does."""
    now = start
    while now <= end:
        world.update(now)
        now = round(now + 0.1, 6)


# -- the props ----------------------------------------------------------------------------


def test_closing_in_the_air_does_not_grab_anything():
    config = MissionConfig()
    world = SimWorld(config, [YELLOW], log=lambda line: None)
    world.drone.x, world.drone.y, world.drone.z = 9.5, 7.0, 1.3       # above the cube
    world.claw.send_close(0.0)
    run_world(world, 0.0, 1.0)
    assert world.claw.get_state(1.0) == "CLOSED"
    assert world.carried is None


def test_closing_on_a_cube_grabs_it_and_opening_sets_it_down():
    config = MissionConfig()
    world = SimWorld(config, [YELLOW], log=lambda line: None)
    world.drone.x, world.drone.y, world.drone.z = 9.6, 7.1, 0.0       # landed on it
    world.claw.send_close(0.0)
    run_world(world, 0.0, 1.0)
    assert world.carried is not None
    world.drone.x, world.drone.y = 4.0, 4.0
    world.claw.send_open(2.0)
    run_world(world, 2.0, 3.0)
    assert world.carried is None
    assert (world.cubes[0].x, world.cubes[0].y) == (4.0, 4.0)
    assert world.camera_view.cubes == [(CubeColor.YELLOW, 4.0, 4.0)]


def test_nfc_tag_is_in_range_only_while_holding_a_cube():
    config = MissionConfig()
    world = SimWorld(config, [YELLOW], log=lambda line: None)
    assert world.nfc_board.tag_in_range() is False
    world.drone.x, world.drone.y, world.drone.z = 9.5, 7.0, 0.0
    world.claw.send_close(0.0)
    run_world(world, 0.0, 1.0)
    assert world.nfc_board.tag_in_range() is True


def test_target_change_mid_search_still_finishes_with_the_new_cube():
    script = GO_YELLOW + [(20.0, {"kind": "target", "color": CubeColor.RED})]
    hub, world, lines = fly(script=script)
    assert hub.state == State.FINISH
    assert world.carried.color == CubeColor.RED
