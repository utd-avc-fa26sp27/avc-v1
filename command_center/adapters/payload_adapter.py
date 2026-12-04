"""Payload adapter: plugs Sriram's NFC reader (ESP32 + M5Stack Unit NFC) into
the hub's payload slot.

Outside (what the hub calls, see Modules in hub.py):
    start_read(now)            begin one read attempt
    get_result(now)            None (still reading) | the message text | "FAILED"
    report_message(message)    send the message toward the leader; returns at once

Inside (Sriram's firmware, "NFC tags/UnitNFC_NDEF_Continuous", used as-is):
    The ESP32 prints plain text lines over USB serial (115200 baud), e.g.

        Tag UID:04A1B2C3D4E580  NFC Forum Type 2  (NTAG215, NFC-A)
          [1] TEXT: Hello Drone!
        Tag removed. Waiting for a tag...

    The three-reader version puts the reader's name first ("[LEFT]   [1] TEXT: ...").
    Only the record lines matter here: "[n] TEXT: <message>" (and "[n] URL:  <link>").

Analogy: the ESP32 is an announcer reading each tag out loud. This adapter
takes notes, and the hub asks it "heard a message yet?"

Never waits: every call reads only the bytes that have already arrived.

A tag read just BEFORE start_read still counts. The firmware reports each
tag once, the moment it comes into range, which can be while the claw is
still closing. Those lines sit unread in the serial buffer until the next
call, so they're picked up then.

TODO (next semester): report_message only logs. The design sends NFC data
to the ground station over Wi-Fi through the ESP32; wire that link in here
(or pass a send function as report=).
"""

from __future__ import annotations

import re
import time

# "[1] TEXT: Hello Drone!" or "[1] URL:  https://..." anywhere in the line
# (the three-reader sketch adds "[LEFT]" first).
RECORD_LINE = re.compile(r"\[\d+\]\s+(TEXT|URL):\s*(.*)$")


def message_in_line(line):
    """The message from one printed line, or None if the line isn't a record."""
    match = RECORD_LINE.search(line)
    if match is None:
        return None
    message = match.group(2).strip()
    if message == "":
        return None
    return message


class PayloadAdapter:
    """Non-blocking NFC reading over a serial port.

    serial_port: anything with read(count) and in_waiting, opened so read()
    never waits (pyserial: timeout=0). Tests and the simulation pass a fake.
    Use PayloadAdapter.open(port) for the real ESP32.

    read_timeout: seconds one attempt waits for a message before "FAILED"
    (the hub retries up to NFC_MAX_RETRIES times). PLACEHOLDER: tune on the drone.
    report: function that sends a message toward the leader (default: log only).
    """

    def __init__(self, serial_port, read_timeout=2.0, report=None, log=print):
        self.serial_port = serial_port
        self.read_timeout = read_timeout
        self.report = report
        self.log = log
        self.partial_line = ""         # bytes received after the last newline
        self.messages_heard = []       # every message seen, oldest first
        self.next_unused = 0           # messages before this index were already handed over
        self.read_started_at = None    # None = no attempt in progress
        self.lines_seen = []           # every line, for logs and the display
        self.reported = []             # messages passed to report_message

    @classmethod
    def open(cls, port="/dev/ttyUSB1", baud=115200, boot_delay=2.0, **settings):
        """Open the real serial port. Startup only: this waits boot_delay.

        Opening the port resets most ESP32 boards, so give it time to boot.
        """
        import serial  # pyserial; only needed for real hardware

        port_handle = serial.Serial(port, baud, timeout=0)
        time.sleep(boot_delay)
        port_handle.reset_input_buffer()
        return cls(port_handle, **settings)

    def close(self):
        self.serial_port.close()

    # -- what the hub calls -------------------------------------------------

    def start_read(self, now):
        self.read_started_at = now
        self.read_new_lines()

    def get_result(self, now):
        if self.read_started_at is None:
            return None
        self.read_new_lines()
        if self.next_unused < len(self.messages_heard):
            message = self.messages_heard[-1]          # newest, if several arrived
            self.next_unused = len(self.messages_heard)
            self.read_started_at = None
            return message
        if now - self.read_started_at >= self.read_timeout:
            self.read_started_at = None
            return "FAILED"
        return None

    def report_message(self, message):
        self.reported.append(message)
        self.log("NFC message for the leader: " + message)
        if self.report is not None:
            self.report(message)

    # -- inside -------------------------------------------------------------

    def read_new_lines(self):
        """Read whatever bytes have arrived and note any messages in them."""
        waiting = self.serial_port.in_waiting
        if not waiting:
            return
        text = self.serial_port.read(waiting).decode("utf-8", errors="replace")
        text = self.partial_line + text.replace("\r", "")
        lines = text.split("\n")
        self.partial_line = lines.pop()               # may be an unfinished line
        for line in lines:
            self.lines_seen.append(line)
            message = message_in_line(line)
            if message is not None:
                self.messages_heard.append(message)
