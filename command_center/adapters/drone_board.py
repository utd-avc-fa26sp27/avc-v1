"""The drone ESP32 that does claw + NFC + voice on one board (drone-esp32/).

It talks plain text over ONE USB serial port (115200 baud):
    Jetson -> board:  "open\\n" / "close\\n"
    board -> Jetson:  "Gripper CLOSE (serial)"     (also "(voice)", "(TOP)", ... when the
                                                    leader's voice or a tag moved it)
                      "[TOP] [1] TEXT: <message>"  (NFC, read by PayloadAdapter as-is)

Two adapters need that one port, so DroneBoard opens it once and gives each its own
view: every byte that arrives is copied to both, and each reads only its own copy.

    board = DroneBoard.open("/dev/ttyUSB0")
    claw = TextClawAdapter(board.view())          # hub's claw slot
    payload = PayloadAdapter(board.view(), log)   # hub's payload slot

TextClawAdapter has the same calls as ClawAdapter (send_open, send_close, get_state,
has_cube), so the hub doesn't change. It also follows moves it didn't ask for (voice
or tag), so the hub always knows where the claw really is.
"""

from __future__ import annotations

import re
import time

GRIPPER_LINE = re.compile(r"Gripper (OPEN|CLOSE)\b")


class DroneBoard:
    """One serial port shared by several readers (each gets every byte)."""

    def __init__(self, serial_port):
        self.serial_port = serial_port
        self.views = []

    @classmethod
    def open(cls, port="/dev/ttyUSB0", baud=115200, boot_delay=2.0):
        import serial  # pyserial; only needed for real hardware

        handle = serial.Serial(port, baud, timeout=0)
        time.sleep(boot_delay)          # opening the port resets the ESP32
        return cls(handle)

    def view(self):
        v = _View(self)
        self.views.append(v)
        return v

    def pump(self):
        waiting = self.serial_port.in_waiting
        if waiting:
            data = self.serial_port.read(waiting)
            for v in self.views:
                v.buffer.extend(data)

    def close(self):
        self.serial_port.close()


class _View:
    """What one adapter sees: write() goes to the port, read() is its own copy."""

    def __init__(self, board):
        self.board = board
        self.buffer = bytearray()

    @property
    def in_waiting(self):
        self.board.pump()
        return len(self.buffer)

    def read(self, count):
        self.board.pump()
        data = bytes(self.buffer[:count])
        del self.buffer[:count]
        return data

    def write(self, data):
        return self.board.serial_port.write(data)

    def close(self):
        pass


class TextClawAdapter:
    """Non-blocking claw control for the drone board's text protocol."""

    def __init__(self, serial_port, travel_time=0.5, reply_timeout=1.0):
        self.serial_port = serial_port
        self.travel_time = travel_time      # seconds the servo takes after the reply
        self.reply_timeout = reply_timeout
        self.state = "UNKNOWN"
        self.moving_to = None
        self.command_time = None
        self.reply_time = None
        self.pending = b""
        self.replies_seen = []

    def send_open(self, now):
        self.start_moving("OPEN", now)

    def send_close(self, now):
        self.start_moving("CLOSED", now)

    def get_state(self, now):
        """"OPEN" | "CLOSED" | "MOVING" | "FAULT" (or "UNKNOWN" before anything)."""
        self.read_lines(now)
        if self.state != "MOVING":
            return self.state
        if self.reply_time is not None:
            if now - self.reply_time >= self.travel_time:
                self.state = self.moving_to
        elif now - self.command_time >= self.reply_timeout:
            self.state = "FAULT"
        return self.state

    def has_cube(self, now):
        """PLACEHOLDER, as in ClawAdapter: no sensor, so 'closed' is the best guess."""
        return self.get_state(now) == "CLOSED"

    def start_moving(self, final_state, now):
        self.serial_port.write(("open\n" if final_state == "OPEN" else "close\n").encode())
        self.state = "MOVING"
        self.moving_to = final_state
        self.command_time = now
        self.reply_time = None

    def read_lines(self, now):
        waiting = self.serial_port.in_waiting
        if not waiting:
            return
        self.pending += self.serial_port.read(waiting)
        *lines, self.pending = self.pending.split(b"\n")
        for raw in lines:
            match = GRIPPER_LINE.search(raw.decode(errors="ignore"))
            if not match:
                continue                      # NFC and other lines: not ours
            reached = "OPEN" if match.group(1) == "OPEN" else "CLOSED"
            self.replies_seen.append(raw.decode(errors="ignore").strip())
            if self.state == "MOVING" and reached == self.moving_to and self.reply_time is None:
                self.reply_time = now         # our command: wait travel_time, then done
            elif self.state != "MOVING":
                self.state = reached          # moved by voice or a tag: follow it
