"""Tests for the NFC payload adapter, using the simulated NFC board (no hardware)."""

from command_center.adapters.payload_adapter import PayloadAdapter, message_in_line
from command_center.fakes import FakeCamera, FakeClaw, FakeFlight, FakeVoice
from command_center.hub import Hub, Modules, State
from command_center.mission_config import MissionConfig
from command_center.mission_setup import build_search
from command_center.types import CubeColor
from sim.nfc_esp32 import SimulatedNfcEsp32


class Switch:
    """A tag that's in range or not, controlled by the test."""

    def __init__(self, on=False):
        self.on = on

    def __call__(self):
        return self.on


def make_adapter(message="CUBE 7", tag_on=False, read_timeout=2.0):
    tag = Switch(tag_on)
    board = SimulatedNfcEsp32(tag_in_range=tag, message=message)
    lines = []
    adapter = PayloadAdapter(board, read_timeout=read_timeout, log=lines.append)
    return adapter, tag, board, lines


# -- reading the firmware's lines --------------------------------------------------


def test_text_record_line():
    assert message_in_line("  [1] TEXT: Hello Drone!") == "Hello Drone!"


def test_url_record_line():
    assert message_in_line("  [1] URL:  https://rtx.com") == "https://rtx.com"


def test_three_reader_version_with_reader_name_first():
    assert message_in_line("[LEFT]   [1] TEXT: CUBE 7") == "CUBE 7"


def test_other_lines_are_not_messages():
    for line in ["Tag UID:04A1B2C3D4E580  NFC Forum Type 2  (NTAG215, NFC-A)",
                 "Tag removed. Waiting for a tag...",
                 "  No NDEF message on tag",
                 "  [1] Other record: TNF=4 type=x size=3",
                 "  [1] TEXT: ",
                 ""]:
        assert message_in_line(line) is None, line


# -- one read attempt ------------------------------------------------------------------


def test_tag_in_range_gives_its_message():
    adapter, tag, board, lines = make_adapter(tag_on=True)
    adapter.start_read(0.0)
    assert adapter.get_result(0.1) == "CUBE 7"


def test_still_reading_returns_none():
    adapter, tag, board, lines = make_adapter(tag_on=False)
    adapter.start_read(0.0)
    assert adapter.get_result(0.5) is None


def test_no_tag_fails_after_the_timeout():
    adapter, tag, board, lines = make_adapter(tag_on=False, read_timeout=2.0)
    adapter.start_read(0.0)
    assert adapter.get_result(1.9) is None
    assert adapter.get_result(2.0) == "FAILED"


def test_blank_tag_fails_after_the_timeout():
    adapter, tag, board, lines = make_adapter(message=None, tag_on=True)
    adapter.start_read(0.0)
    assert adapter.get_result(1.0) is None
    assert adapter.get_result(2.5) == "FAILED"


def test_tag_that_arrives_mid_attempt_is_read():
    adapter, tag, board, lines = make_adapter(tag_on=False)
    adapter.start_read(0.0)
    assert adapter.get_result(0.5) is None
    tag.on = True
    assert adapter.get_result(0.6) == "CUBE 7"


def test_tag_read_just_before_start_read_still_counts():
    """The firmware reports a tag the moment it's in range, maybe while the claw closes."""
    adapter, tag, board, lines = make_adapter(tag_on=True)
    board.update()                       # reported, but nobody has read the port yet
    adapter.start_read(5.0)
    assert adapter.get_result(5.1) == "CUBE 7"


def test_each_message_is_handed_over_once():
    adapter, tag, board, lines = make_adapter(tag_on=True)
    adapter.start_read(0.0)
    assert adapter.get_result(0.1) == "CUBE 7"
    adapter.start_read(1.0)              # same tag still in range: not reported again
    assert adapter.get_result(3.5) == "FAILED"


def test_no_attempt_in_progress_returns_none():
    adapter, tag, board, lines = make_adapter(tag_on=True)
    assert adapter.get_result(0.0) is None


class TrickleSerial:
    """Delivers the bytes a few at a time, like a real serial port."""

    def __init__(self, data, size):
        self.data = data
        self.size = size

    @property
    def in_waiting(self):
        return min(len(self.data), self.size)

    def read(self, count):
        chunk = self.data[:count]
        self.data = self.data[count:]
        return chunk


def test_lines_split_across_reads_are_joined():
    port = TrickleSerial(b"Tag UID:04A1  NFC Forum Type 2\r\n  [1] TEXT: CUBE 7\r\n", size=7)
    adapter = PayloadAdapter(port, log=lambda line: None)
    adapter.start_read(0.0)
    result = None
    now = 0.0
    while result is None:
        now = now + 0.1
        result = adapter.get_result(now)
    assert result == "CUBE 7"


# -- reporting -------------------------------------------------------------------------


def test_report_message_logs_and_calls_the_sender():
    sent = []
    adapter, tag, board, lines = make_adapter()
    adapter.report = sent.append
    adapter.report_message("CUBE 7")
    assert sent == ["CUBE 7"]
    assert adapter.reported == ["CUBE 7"]
    assert any("CUBE 7" in line for line in lines)


# -- plugged into the hub ---------------------------------------------------------------


def test_whole_mission_reads_the_tag_through_the_adapter():
    """Real hub + Search + adapter; the tag is in range while the claw holds the cube."""
    config = MissionConfig()
    flight = FakeFlight()
    claw = FakeClaw()
    board = SimulatedNfcEsp32(tag_in_range=lambda: claw.holding, message="CUBE 7")
    payload = PayloadAdapter(board, log=lambda line: None)
    hub = Hub(Modules(
        search=build_search(config),
        pose_source=flight,
        camera=FakeCamera(flight, [(CubeColor.YELLOW, 9.5, 7.0)]),
        voice=FakeVoice([(0.0, {"kind": "target", "color": CubeColor.YELLOW}),
                         (0.0, {"kind": "start"})]),
        flight=flight,
        claw=claw,
        payload=payload,
    ), config, log=lambda line: None)

    now = 0.0
    while hub.state != State.FINISH and now < 900:
        hub.tick(now)
        now = round(now + 0.1, 6)

    assert hub.nfc_message == "CUBE 7"
    assert payload.reported == ["CUBE 7"]
    assert hub.cube_retrieved
