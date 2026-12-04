"""A pretend claw board (ESP32 running Hudson's claw-driver firmware).

Speaks the real packet format through the team's real packet.py: reads the
"open" / "close" packets the claw adapter sends and answers "claw_opened" /
"claw_closed", like the firmware does. Anything else gets "invalid_command".
Looks like a pyserial port to the adapter: write(), in_waiting, read(), close().

    board = SimulatedClawEsp32()
    claw = ClawAdapter(board)            # the real adapter, unchanged
"""

from __future__ import annotations

from command_center.adapters.claw_adapter import load_packet_module

REPLIES = {"open": "claw_opened", "close": "claw_closed"}


class SimulatedClawEsp32:
    def __init__(self):
        self.packet = load_packet_module()
        self.parser = self.packet.PacketParser()
        self.outgoing = b""            # bytes waiting for the adapter to read
        self.commands_received = []    # every command, for tests and the display

    def write(self, data):
        self.parser.feed(data)
        packet = self.parser.nextPacket()
        while packet is not None:
            command = packet.getPayloadString()
            self.commands_received.append(command)
            reply = REPLIES.get(command, "invalid_command")
            self.outgoing = self.outgoing + self.packet.Packet.fromString(reply).toBytes()
            packet = self.parser.nextPacket()

    @property
    def in_waiting(self):
        return len(self.outgoing)

    def read(self, count):
        data = self.outgoing[:count]
        self.outgoing = self.outgoing[count:]
        return data

    def close(self):
        pass
