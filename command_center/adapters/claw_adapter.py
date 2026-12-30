"""Claw adapter: plugs Hudson's claw (ESP32 firmware) and Sriram's packet.py
into the hub's claw slot.

Outside (what the hub calls, see Modules in hub.py):
    send_open(now), send_close(now), get_state(now), has_cube(now)

Inside (the team's existing code, used as-is):
    claw/claw-jetson/packet.py: Packet (builds a message) and PacketParser
    (pulls replies out of the byte stream).

Why an adapter: packet.py's ClawSerial.command() WAITS up to 1 s for a
reply. The hub ticks 10 times a second and must never wait (or the
emergency check freezes too). So this adapter sends a command and returns
at once, then on each get_state() reads whatever bytes have arrived so far.

Two facts from the firmware review shape the states:
    - The ESP32 has no way to feel whether the claw really moved. It tells the
      servo to move, waits a fixed 0.75 s, then replies "claw_closed". This
      adapter waits travel_time more: CLOSED = reply received + travel_time.
    - No reply within reply_timeout = FAULT (unplugged, crashed, garbled).
      Two commands sent together take about 1.5 s to answer, longer than
      reply_timeout: see item 2 in docs/lab_checklist.md.
"""

from __future__ import annotations

import importlib.util
import os
import time

PACKET_PY_PATH = os.path.join(
    os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))),
    "claw", "claw-jetson", "packet.py",
)

EXPECTED_REPLY = {"OPEN": "claw_opened", "CLOSED": "claw_closed"}
COMMAND_TEXT = {"OPEN": "open", "CLOSED": "close"}


def load_packet_module(path=PACKET_PY_PATH):
    """Load Sriram's packet.py.

    It lives in a folder named "claw-jetson", and Python can't import a name
    with a hyphen, so it's loaded by file path. If the folder is renamed to
    claw_jetson, this still works (just update PACKET_PY_PATH).
    """
    spec = importlib.util.spec_from_file_location("claw_packet", path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


class ClawAdapter:
    """Non-blocking claw control over a serial port.

    serial_port: anything with write(bytes), read(count) and in_waiting,
    opened so read() never waits (pyserial: timeout=0). Tests pass a fake.
    Use ClawAdapter.open(port) for the real ESP32.
    """

    def __init__(self, serial_port, travel_time=0.5, reply_timeout=1.0, packet_module=None):
        self.serial_port = serial_port
        self.travel_time = travel_time        # seconds the servo takes to move. PLACEHOLDER: measure
        self.reply_timeout = reply_timeout    # seconds to wait for the ESP32's reply
        self.packet = packet_module if packet_module is not None else load_packet_module()
        self.parser = self.packet.PacketParser()

        self.state = "UNKNOWN"                # until the first command
        self.moving_to = None                 # "OPEN" or "CLOSED"
        self.command_time = None
        self.reply_time = None
        self.replies_seen = []                # every reply text, for logs and tests

    @classmethod
    def open(cls, port="/dev/ttyUSB0", baud=9600, boot_delay=2.0, **settings):
        """Open the real serial port. Startup only: this waits boot_delay.

        Opening the port resets most ESP32 boards (packet.py notes this), so
        give it time to boot before the mission starts.
        """
        import serial  # pyserial; only needed for real hardware

        port_handle = serial.Serial(port, baud, timeout=0)
        time.sleep(boot_delay)
        port_handle.reset_input_buffer()
        return cls(port_handle, **settings)

    def close(self):
        self.serial_port.close()

    # -- what the hub calls -------------------------------------------------

    def send_open(self, now):
        self.start_moving("OPEN", now)

    def send_close(self, now):
        self.start_moving("CLOSED", now)

    def get_state(self, now):
        """"OPEN" | "CLOSED" | "MOVING" | "FAULT" (or "UNKNOWN" before any command)."""
        self.read_replies(now)
        if self.state != "MOVING":
            return self.state
        if self.reply_time is not None:
            if now - self.reply_time >= self.travel_time:
                self.state = self.moving_to
        elif now - self.command_time >= self.reply_timeout:
            self.state = "FAULT"
        return self.state

    def has_cube(self, now):
        """PLACEHOLDER. The claw has no sensor, so this can only say "closed".

        It can't notice a dropped cube. Isaac's report lists "code can
        recognize when the cube has been picked up" as done: ask Hudson how,
        and use that signal here.
        """
        return self.get_state(now) == "CLOSED"

    # -- inside -------------------------------------------------------------

    def start_moving(self, final_state, now):
        message = self.packet.Packet.fromString(COMMAND_TEXT[final_state])
        self.serial_port.write(message.toBytes())
        self.state = "MOVING"
        self.moving_to = final_state
        self.command_time = now
        self.reply_time = None

    def read_replies(self, now):
        """Take whatever bytes have arrived (never waits) and act on full replies."""
        waiting = self.serial_port.in_waiting
        if waiting:
            self.parser.feed(self.serial_port.read(waiting))

        packet = self.parser.nextPacket()
        while packet is not None:
            reply = packet.getPayloadString()
            self.replies_seen.append(reply)
            if self.state == "MOVING":
                if reply == EXPECTED_REPLY[self.moving_to] and self.reply_time is None:
                    self.reply_time = now
                elif reply == "invalid_command":
                    self.state = "FAULT"
            # Anything else (a late reply to an earlier command) is ignored.
            packet = self.parser.nextPacket()
