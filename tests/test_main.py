"""Whole missions through main.py, in simulated time (no waiting, no hardware)."""

from command_center.hub import State
from command_center.types import CubeColor
from main import (Mission, MissionLog, main, make_parser, run_fast, run_in_fixed_steps,
                  run_real_time)


def fly(*options):
    args = make_parser().parse_args(["--fast", "--no-model", *options])
    log = MissionLog(echo=False)
    mission = Mission(args, log=log, background_voice=False)
    try:
        run_fast(mission)
    finally:
        mission.close()
    return mission, "\n".join(log.lines)


def test_scripted_story_ends_with_the_black_cube_home():
    """The demo story: red first, then 'the black one is the target now'."""
    mission, log = fly()
    hub = mission.hub
    assert hub.state == State.FINISH
    assert hub.target_color == CubeColor.BLACK
    assert mission.world.carried.color == CubeColor.BLACK
    assert hub.nfc_message == "DELIVER TO START"
    assert hub.landing_margin > 0
    assert State.EMERGENCY_LAND not in hub.state_history


def test_every_real_adapter_did_its_part():
    mission, log = fly()
    assert mission.world.claw_board.commands_received == ["open", "close"]   # claw packets
    assert mission.world.payload.reported == ["DELIVER TO START"]             # NFC adapter
    assert "regex" in log                                                     # Ani's parser
    assert "avoid" in log                                                     # avoid zone reached Search
    assert mission.search.avoid_zones                                         # ...and Search has it


def test_a_different_config_flies_a_different_field():
    mission, log = fly("--config", "config/changed.json")
    assert mission.config.start_corner == "NE"
    assert (mission.search.field_width, mission.search.field_length) == (11.0, 12.0)
    assert mission.hub.state == State.FINISH
    assert "southwest quarter" in log              # avoid line follows the start corner


def test_summary_reports_the_outcome():
    mission, log = fly()
    summary = mission.summary()
    assert "DELIVER TO START" in summary
    assert "carrying the black cube" in summary
    assert "inside the start zone" in summary


def test_fast_mode_needs_the_scripted_leader(capsys):
    assert main(["--fast", "--voice", "keyboard", "--no-model"]) == 2
    assert "only work with the scripted leader" in capsys.readouterr().out


def test_a_missing_board_explains_instead_of_crashing(capsys):
    assert main(["--fast", "--no-model", "--claw", "/dev/no_such_port"]) == 1
    out = capsys.readouterr().out
    assert "Couldn't open the real hardware" in out
    assert "Serial ports on this computer" in out


def test_i2c_without_a_jetson_explains_instead_of_crashing(capsys, monkeypatch):
    import command_center.adapters.i2c_voice_source as i2c_source

    def no_i2c(path=None):
        raise ImportError("No module named 'smbus2'")

    monkeypatch.setattr(i2c_source, "load_i2c_module", no_i2c)
    assert main(["--no-model", "--voice", "i2c"]) == 1
    assert "only works on the Jetson" in capsys.readouterr().out


class SlowComputer:
    """A pretend clock for a computer that needs extra time for every picture."""

    def __init__(self, seconds_per_picture, ticks_per_picture):
        self.time = 100.0
        self.seconds_per_picture = seconds_per_picture
        self.ticks_per_picture = ticks_per_picture
        self.tick_times = []

    def clock(self):
        return self.time

    def sleep(self, seconds):
        self.time = self.time + seconds

    def on_tick(self, mission, now):
        mission.voice.understand_waiting()       # no background thread in tests
        self.tick_times.append(now)
        if len(self.tick_times) % self.ticks_per_picture == 0:
            self.time = self.time + self.seconds_per_picture


def fly_on(computer):
    args = make_parser().parse_args(["--no-model"])
    mission = Mission(args, log=MissionLog(echo=False), background_voice=False)
    end = run_in_fixed_steps(mission, on_tick=computer.on_tick, clock=computer.clock,
                             sleep=computer.sleep)
    mission.close()
    return mission, end


def test_a_slow_computer_never_skips_a_camera_look():
    """The Expo bug: slow drawing made the drone jump ahead and fly past cubes."""
    computer = SlowComputer(seconds_per_picture=1.5, ticks_per_picture=1)
    mission, end = fly_on(computer)
    for i in range(1, len(computer.tick_times)):
        assert abs(computer.tick_times[i] - computer.tick_times[i - 1] - 0.1) < 0.001
    assert mission.world.carried.color == CubeColor.BLACK
    assert mission.hub.landing_margin > 0


def test_missed_ticks_are_caught_up_so_the_mission_keeps_real_time():
    computer = SlowComputer(seconds_per_picture=1.0, ticks_per_picture=20)
    mission, end = fly_on(computer)
    real_seconds = computer.time - 100.0
    assert abs(real_seconds - end) < 1.5
    assert mission.world.carried.color == CubeColor.BLACK


def test_a_real_board_keeps_the_real_clock(monkeypatch):
    """Replaying ticks quickly would look like a board that stopped answering."""
    used = []
    monkeypatch.setattr("main.run_on_wall_clock", lambda mission, on_tick: used.append("wall"))
    monkeypatch.setattr("main.run_in_fixed_steps", lambda mission, on_tick: used.append("steps"))
    args = make_parser().parse_args(["--no-model"])
    mission = Mission(args, log=MissionLog(echo=False), background_voice=False)
    run_real_time(mission)
    args.claw = "/dev/ttyUSB0"
    run_real_time(mission)
    args.claw = ""
    args.nfc = "/dev/ttyUSB1"
    run_real_time(mission)
    mission.close()
    assert used == ["steps", "wall", "wall"]
