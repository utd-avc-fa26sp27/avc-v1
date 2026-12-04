"""Tests for the voice adapter, with a fake interpreter (no LLM needed).

The fake returns the same Interpretation the real llm_intent.interpret() does,
so these tests check the translation into hub commands. A few tests use the
real interpreter with the LLM unreachable, which falls back to the regex parser.
"""

import threading
import time

from command_center.adapters.voice_adapter import VoiceAdapter
from command_center.types import CubeColor
from nlp.field_geometry import region_rect
from nlp.intent import FT, FieldConfig
from nlp.llm_intent import Interpretation

NO_LLM = "http://127.0.0.1:9"   # nothing listens here: the regex fallback answers


class FakeInterpreter:
    """Answers each sentence with the commands it was given for it."""

    def __init__(self, answers):
        self.answers = answers   # sentence -> list of NLP command dicts

    def __call__(self, text):
        commands = self.answers.get(text, [])
        return Interpretation(text, commands, "llm" if commands else "none", 0.1)


def make_adapter(answers, field=None):
    lines = []
    adapter = VoiceAdapter(field=field, interpreter=FakeInterpreter(answers),
                           log=lines.append, background=False)
    return adapter, lines


def say(adapter, *sentences):
    for sentence in sentences:
        adapter.hear(sentence)
    adapter.understand_waiting()
    return adapter.get_commands(0.0)


def test_retrieve_becomes_a_target_with_a_cube_color():
    adapter, lines = make_adapter({"get blue": [{"cmd": "retrieve", "color": "blue", "region": None}]})
    assert say(adapter, "get blue") == [{"kind": "target", "color": CubeColor.BLUE}]


def test_arm_becomes_start():
    adapter, lines = make_adapter({"turn on": [{"cmd": "arm"}]})
    assert say(adapter, "turn on") == [{"kind": "start"}]


def test_abort_becomes_abort_and_stealth_is_logged():
    adapter, lines = make_adapter({"hide": [{"cmd": "abort", "stealth": True}]})
    assert say(adapter, "hide") == [{"kind": "abort"}]
    assert any("stealth" in line for line in lines)


def test_avoid_sends_every_zone_said_so_far():
    """set_avoid replaces the list, so each avoid carries all the zones."""
    field = FieldConfig()
    adapter, lines = make_adapter({"no sw": [{"cmd": "avoid_region", "region": "SW"}],
                                   "no ne": [{"cmd": "avoid_region", "region": "NE"}]}, field)
    assert say(adapter, "no sw") == [{"kind": "avoid", "zones": [region_rect("SW", field)]}]
    assert say(adapter, "no ne") == [{"kind": "avoid", "zones": [region_rect("NE", field),
                                                                 region_rect("SW", field)]}]


def test_zones_are_in_the_field_frame_of_the_start_corner():
    """Start in the NE corner: the NE quarter is next to the origin."""
    field = FieldConfig(start_corner="NE")
    adapter, lines = make_adapter({"no ne": [{"cmd": "avoid_region", "region": "NE"}]}, field)
    half = field.width_m / 2
    (zone,) = say(adapter, "no ne")[0]["zones"]
    assert zone == (0, 0, half, half)


def test_start_corner_change_moves_the_zones_already_sent():
    adapter, lines = make_adapter({"no sw": [{"cmd": "avoid_region", "region": "SW"}],
                                   "start ne": [{"cmd": "set_start_corner", "corner": "NE"}]})
    near_origin = say(adapter, "no sw")[0]["zones"]
    moved = say(adapter, "start ne")
    assert len(moved) == 1 and moved[0]["kind"] == "avoid"
    assert moved[0]["zones"] != near_origin
    assert adapter.field.start_corner == "NE"


def test_spoken_field_size_that_search_cant_match_is_ignored():
    """Search is built once at launch; a new size would put zones in the wrong place."""
    adapter, lines = make_adapter({"size": [{"cmd": "set_field_size", "width": 40, "length": 45,
                                             "unit": "ft"}]})
    assert say(adapter, "size") == []
    assert abs(adapter.field.width_m - 15 * 3 * FT) < 1e-9          # unchanged
    assert any("set the field at launch" in line for line in lines)


def test_spoken_field_size_that_matches_search_is_accepted():
    adapter, lines = make_adapter({"size": [{"cmd": "set_field_size", "width": 45, "length": 45,
                                             "unit": "ft"}]})
    say(adapter, "size")
    assert any("field now" in line for line in lines)


def test_start_corner_change_on_a_rectangular_field_is_ignored():
    """SE start swaps Search's width and length, which Search can't do after launch."""
    field = FieldConfig(width_m=12.0, length_m=14.0)
    adapter, lines = make_adapter({"start se": [{"cmd": "set_start_corner", "corner": "SE"}]}, field)
    say(adapter, "start se")
    assert adapter.field.start_corner == "SW"


def test_commands_without_a_hub_kind_are_logged_not_sent():
    adapter, lines = make_adapter({
        "moved": [{"cmd": "location_hint", "color": "blue", "region": "NE"}],
        "route": [{"cmd": "route_constraint", "stay_in": "S", "until": "E"}],
        "blue ne": [{"cmd": "retrieve", "color": "blue", "region": "NE"}],
    })
    assert say(adapter, "moved", "route") == []
    assert say(adapter, "blue ne") == [{"kind": "target", "color": CubeColor.BLUE}]
    assert sum("not sent" in line for line in lines) == 3


def test_not_understood_sends_nothing_and_is_logged():
    adapter, lines = make_adapter({})
    assert say(adapter, "what's the weather") == []
    assert any("not understood" in line for line in lines)


def test_every_sentence_is_logged_with_how_it_was_read():
    """Appendix B: communication between the leader and the vehicle."""
    adapter, lines = make_adapter({"get red": [{"cmd": "retrieve", "color": "red", "region": None}]})
    say(adapter, "get red")
    assert any("get red" in line and "llm" in line and "retrieve" in line for line in lines)
    assert adapter.heard[0].text == "get red"


def test_each_command_is_handed_over_once():
    adapter, lines = make_adapter({"turn on": [{"cmd": "arm"}]})
    adapter.hear("turn on")
    adapter.understand_waiting()
    assert adapter.get_commands(0.0) == [{"kind": "start"}]
    assert adapter.get_commands(0.1) == []


def test_interpreter_crash_is_logged_and_the_next_sentence_still_works():
    def flaky(text):
        if text == "boom":
            raise RuntimeError("model crashed")
        return Interpretation(text, [{"cmd": "arm"}], "llm", 0.1)

    lines = []
    adapter = VoiceAdapter(interpreter=flaky, log=lines.append, background=False)
    assert say(adapter, "boom", "turn on") == [{"kind": "start"}]
    assert any("interpreter failed" in line for line in lines)


def slow_interpreter(release, commands):
    """An LLM stand-in that waits until `release` is set."""
    def slow(text):
        release.wait(timeout=5.0)
        return Interpretation(text, commands, "llm", 3.0)
    return slow


def wait_for_commands(adapter, seconds=2.0):
    commands = []
    deadline = time.monotonic() + seconds
    while not commands and time.monotonic() < deadline:
        commands = adapter.get_commands(0.0)
        time.sleep(0.01)
    return commands


def test_get_commands_never_waits_for_a_slow_llm():
    """The worker thread waits for the LLM; the hub doesn't."""
    release = threading.Event()
    adapter = VoiceAdapter(interpreter=slow_interpreter(release, [{"cmd": "arm"}]),
                           log=lambda line: None)
    try:
        adapter.hear("turn on")
        started = time.monotonic()
        assert adapter.get_commands(0.0) == []
        assert time.monotonic() - started < 0.05

        release.set()
        assert wait_for_commands(adapter) == [{"kind": "start"}]
    finally:
        adapter.close()


def test_abort_skips_the_line_while_the_llm_is_busy():
    """A stuck LLM (or a long sentence ahead in line) never delays an abort."""
    release = threading.Event()
    adapter = VoiceAdapter(interpreter=slow_interpreter(release, [{"cmd": "arm"}]),
                           log=lambda line: None)
    try:
        adapter.hear("Keep out of the eastern half and fetch the blue die.")  # LLM busy on this
        adapter.hear("Abort the mission!")
        assert adapter.get_commands(0.0) == [{"kind": "abort"}]                 # at once
    finally:
        release.set()
        adapter.close()


def test_abort_is_not_sent_twice_when_the_llm_also_hears_it():
    adapter, lines = make_adapter({"abort now, stay quiet": [{"cmd": "abort", "stealth": True}]})
    assert say(adapter, "abort now, stay quiet") == [{"kind": "abort"}]
    assert any("stealth" in line for line in lines)        # the LLM's details still logged


def test_field_settings_are_ignored_after_start():
    """Search took off with the old field; zones in a new frame would be wrong."""
    adapter, lines = make_adapter({
        "no sw": [{"cmd": "avoid_region", "region": "SW"}],
        "turn on": [{"cmd": "arm"}],
        "start ne": [{"cmd": "set_start_corner", "corner": "NE"}],
        "size": [{"cmd": "set_field_size", "width": 40, "length": 45, "unit": "ft"}],
    })
    say(adapter, "no sw", "turn on")
    assert say(adapter, "start ne", "size") == []
    assert adapter.field.start_corner == "SW"
    assert sum("only before takeoff" in line for line in lines) == 2


def test_field_settings_before_start_still_work():
    adapter, lines = make_adapter({
        "start ne": [{"cmd": "set_start_corner", "corner": "NE"}],
        "turn on": [{"cmd": "arm"}],
    })
    say(adapter, "start ne", "turn on")
    assert adapter.field.start_corner == "NE"


def test_regex_fallback_when_the_llm_is_down():
    lines = []
    adapter = VoiceAdapter(llm_url=NO_LLM, log=lines.append, background=False)
    assert say(adapter, "Retrieve the blue box and bring it back to the starting zone.") == [
        {"kind": "target", "color": CubeColor.BLUE}]
    assert adapter.heard[0].source == "regex"


def fly_hub(voice, during=None):
    """A whole pretend mission with the voice adapter in the voice slot."""
    from command_center.fakes import FakeCamera, FakeClaw, FakeFlight, FakePayload
    from command_center.hub import Hub, Modules, State
    from search.snake_planner import SnakePlanner

    flight = FakeFlight()
    hub = Hub(Modules(
        search=SnakePlanner(13.716, 13.716, 1.3, 2.0, 1.0),
        pose_source=flight,
        camera=FakeCamera(flight, [(CubeColor.RED, 5.0, 3.0)]),
        voice=voice,
        flight=flight,
        claw=FakeClaw(),
        payload=FakePayload(),
    ), log=lambda line: None)

    now = 0.0
    while hub.state != State.FINISH and now < 600:
        if during is not None:
            during(hub, now)
        hub.tick(now)
        now = round(now + 0.1, 6)
    return hub


def test_adapter_drives_a_whole_hub_mission():
    """The leader's words, through the real regex fallback, fly a mission."""
    from command_center.hub import State

    voice = VoiceAdapter(llm_url=NO_LLM, log=lambda line: None, background=False)
    voice.hear("Retrieve the red box and bring it back to the starting zone.")
    voice.hear("turn on")
    voice.understand_waiting()

    hub = fly_hub(voice)
    assert hub.state == State.FINISH
    assert hub.target_color == CubeColor.RED
    assert hub.cube_retrieved
    assert State.EMERGENCY_LAND not in hub.state_history


def test_spoken_abort_mid_mission_lands_the_drone():
    from command_center.hub import State

    voice = VoiceAdapter(llm_url=NO_LLM, log=lambda line: None, background=False)
    voice.hear("Retrieve the red box.")
    voice.hear("turn on")
    voice.understand_waiting()

    def abort_at_ten_seconds(hub, now):
        if now == 10.0:
            voice.hear("Abort the mission, remain undetected.")
            voice.understand_waiting()

    hub = fly_hub(voice, abort_at_ten_seconds)
    assert State.EMERGENCY_LAND in hub.state_history
    assert not hub.cube_retrieved


# -- ready-made commands (BrainChip keyword path over I2C) ----------------------------


def packet_adapter():
    lines = []
    adapter = VoiceAdapter(interpreter=FakeInterpreter({}), log=lines.append, background=False)
    return adapter, lines


def send_packets(adapter, *packets):
    adapter.hear_commands(list(packets), source="i2c")
    adapter.understand_waiting()
    return adapter.get_commands(0.0)


def test_packet_retrieve_becomes_a_target():
    adapter, lines = packet_adapter()
    commands = send_packets(adapter, {"cmd": "retrieve", "color": "red", "region": None})
    assert commands == [{"kind": "target", "color": CubeColor.RED}]


def test_packet_arm_becomes_start():
    adapter, lines = packet_adapter()
    assert send_packets(adapter, {"cmd": "arm"}) == [{"kind": "start"}]


def test_packet_abort_skips_the_line_and_is_sent_once():
    adapter, lines = packet_adapter()
    adapter.hear_commands([{"cmd": "abort", "stealth": False}], source="i2c")
    assert adapter.get_commands(0.0) == [{"kind": "abort"}]    # before any interpreting
    adapter.understand_waiting()
    assert adapter.get_commands(0.1) == []                     # not twice


def test_packet_abort_jumps_ahead_of_a_slow_sentence():
    release = threading.Event()
    adapter = VoiceAdapter(interpreter=slow_interpreter(release, [{"cmd": "arm"}]),
                           log=lambda line: None)
    try:
        adapter.hear("Keep out of the eastern half and fetch the blue die.")
        adapter.hear_commands([{"cmd": "abort", "stealth": False}], source="i2c")
        assert adapter.get_commands(0.0) == [{"kind": "abort"}]
    finally:
        release.set()
        adapter.close()


def test_unknown_keyword_is_logged_not_sent():
    adapter, lines = packet_adapter()
    assert send_packets(adapter, {"cmd": "kws", "word": "left"}) == []
    assert any("not sent" in line and "left" in line for line in lines)


def test_malformed_packets_are_dropped_not_crashing():
    adapter, lines = packet_adapter()
    commands = send_packets(adapter, "garbage", {"no_cmd": 1},
                            {"cmd": "retrieve", "color": "green"},
                            {"cmd": "arm"})
    assert commands == [{"kind": "start"}]                     # the good one still works
    assert sum("ignored" in line for line in lines) == 3


def test_packets_are_logged_with_their_source():
    adapter, lines = packet_adapter()
    send_packets(adapter, {"cmd": "arm"})
    assert any("i2c packet" in line for line in lines)
    assert adapter.heard[-1].source == "i2c"


def test_packet_and_sentence_mix_in_order():
    adapter, lines = make_adapter({"get blue": [{"cmd": "retrieve", "color": "blue", "region": None}]})
    adapter.hear("get blue")
    adapter.hear_commands([{"cmd": "arm"}], source="i2c")
    adapter.understand_waiting()
    assert adapter.get_commands(0.0) == [{"kind": "target", "color": CubeColor.BLUE},
                                         {"kind": "start"}]
