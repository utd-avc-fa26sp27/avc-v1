"""Tests for the claw adapter, with a fake serial port (no hardware needed).

The fake ESP32 replies are built with Sriram's own packet.py, so these tests
also check the adapter speaks the same protocol as the firmware.
"""

from command_center.adapters.claw_adapter import ClawAdapter, load_packet_module

PACKET = load_packet_module()


class FakeSerialPort:
    """Pretends to be the USB serial link to the ESP32."""

    def __init__(self):
        self.written = []       # every byte string the adapter sent
        self.incoming = b""     # bytes waiting to be read
        self.closed = False

    def write(self, data):
        self.written.append(data)

    @property
    def in_waiting(self):
        return len(self.incoming)

    def read(self, count):
        data = self.incoming[:count]
        self.incoming = self.incoming[count:]
        return data

    def close(self):
        self.closed = True

    # -- test helpers --
    def esp32_replies(self, text):
        self.incoming = self.incoming + PACKET.Packet.fromString(text).toBytes()

    def esp32_prints(self, raw):
        """Plain text the firmware prints on the same line (e.g. "NAK")."""
        self.incoming = self.incoming + raw

    def sent_commands(self):
        parser = PACKET.PacketParser()
        for data in self.written:
            parser.feed(data)
        commands = []
        packet = parser.nextPacket()
        while packet is not None:
            commands.append(packet.getPayloadString())
            packet = parser.nextPacket()
        return commands


def make_adapter():
    port = FakeSerialPort()
    adapter = ClawAdapter(port, travel_time=0.5, reply_timeout=1.0, packet_module=PACKET)
    return adapter, port


def test_send_close_writes_a_valid_close_packet_and_returns_at_once():
    adapter, port = make_adapter()
    adapter.send_close(0.0)
    assert port.sent_commands() == ["close"]
    assert adapter.get_state(0.0) == "MOVING"


def test_closed_only_after_reply_plus_travel_time():
    adapter, port = make_adapter()
    adapter.send_close(0.0)
    port.esp32_replies("claw_closed")
    assert adapter.get_state(0.1) == "MOVING"   # reply seen, servo still moving
    assert adapter.get_state(0.5) == "MOVING"
    assert adapter.get_state(0.6) == "CLOSED"   # 0.1 + 0.5 travel time


def test_open_works_the_same_way():
    adapter, port = make_adapter()
    adapter.send_open(0.0)
    port.esp32_replies("claw_opened")
    adapter.get_state(0.1)
    assert adapter.get_state(0.7) == "OPEN"
    assert port.sent_commands() == ["open"]


def test_no_reply_means_fault():
    adapter, port = make_adapter()
    adapter.send_close(0.0)
    assert adapter.get_state(0.9) == "MOVING"
    assert adapter.get_state(1.0) == "FAULT"


def test_invalid_command_reply_means_fault():
    adapter, port = make_adapter()
    adapter.send_close(0.0)
    port.esp32_replies("invalid_command")
    assert adapter.get_state(0.1) == "FAULT"


def test_reply_split_across_reads_still_works():
    adapter, port = make_adapter()
    adapter.send_close(0.0)
    whole = PACKET.Packet.fromString("claw_closed").toBytes()
    port.incoming = whole[:5]
    assert adapter.get_state(0.1) == "MOVING"
    port.incoming = whole[5:]
    adapter.get_state(0.2)
    assert adapter.get_state(0.8) == "CLOSED"


def test_debug_text_and_nak_on_the_line_are_skipped():
    adapter, port = make_adapter()
    adapter.send_close(0.0)
    port.esp32_prints(b"NAK\r\nboot noise ")
    port.esp32_replies("claw_closed")
    adapter.get_state(0.1)
    assert adapter.get_state(0.7) == "CLOSED"


def test_late_reply_to_an_earlier_command_is_ignored():
    adapter, port = make_adapter()
    adapter.send_open(0.0)
    adapter.send_close(0.1)             # changed its mind before "opened" arrived
    port.esp32_replies("claw_opened")   # late reply to the open
    assert adapter.get_state(0.2) == "MOVING"
    assert adapter.get_state(1.2) == "FAULT"   # never got "claw_closed"


def test_has_cube_is_true_only_when_closed():
    adapter, port = make_adapter()
    assert adapter.has_cube(0.0) is False
    adapter.send_close(0.0)
    port.esp32_replies("claw_closed")
    adapter.get_state(0.1)
    assert adapter.has_cube(0.7) is True


def test_adapter_drives_a_whole_hub_pickup():
    """The adapter in the real hub: a fake mission reaches PICKUP, the adapter
    sends "close", the fake ESP32 answers, and the mission finishes."""
    from command_center.fakes import FakeCamera, FakeFlight, FakePayload, FakeVoice
    from command_center.hub import Hub, Modules, State
    from command_center.types import CubeColor
    from search.snake_planner import SnakePlanner

    class AutoReplyingPort(FakeSerialPort):
        """A fake ESP32 that answers every command, like the real firmware."""

        def write(self, data):
            FakeSerialPort.write(self, data)
            for command in self.sent_commands()[len(self.answered):]:
                self.answered.append(command)
                self.esp32_replies("claw_closed" if command == "close" else "claw_opened")

    port = AutoReplyingPort()
    port.answered = []
    claw = ClawAdapter(port, packet_module=PACKET)
    flight = FakeFlight()
    hub = Hub(Modules(
        search=SnakePlanner(13.716, 13.716, 1.3, 2.0, 1.0),
        pose_source=flight,
        camera=FakeCamera(flight, [(CubeColor.RED, 5.0, 3.0)]),
        voice=FakeVoice([(0.0, {"kind": "target", "color": CubeColor.RED}),
                         (0.0, {"kind": "start"})]),
        flight=flight,
        claw=claw,
        payload=FakePayload(),
    ), log=lambda line: None)

    now = 0.0
    while hub.state != State.FINISH and now < 600:
        hub.tick(now)
        now = round(now + 0.1, 6)

    assert hub.state == State.FINISH
    assert State.PICKUP in hub.state_history
    assert hub.cube_retrieved
    assert port.sent_commands() == ["open", "close"]  # open in pre-flight, close at pickup
