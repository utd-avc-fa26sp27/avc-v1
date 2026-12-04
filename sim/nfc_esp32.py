"""A pretend NFC reader board (ESP32 + Unit NFC) for the simulation and tests.

Prints the same lines as Sriram's firmware ("NFC tags/UnitNFC_NDEF_Continuous"):
each tag is reported once when it comes into range, and "Tag removed" when it
leaves. Looks like a pyserial port to the adapter: in_waiting, read(), close().

    reader = SimulatedNfcEsp32(tag_in_range=lambda: claw.holding,
                               message="CUBE 7")
    payload = PayloadAdapter(reader)
"""

from __future__ import annotations

BANNER = "\n=== Unit NFC NDEF reader (Type 2/4/5) ===\nReady. Tap a tag...\n"


class SimulatedNfcEsp32:
    """tag_in_range: function returning True while a tag is next to the reader
    (in the simulation: while the claw holds the cube).
    message: the text stored on the tag. None = a blank tag (no NDEF message).
    """

    def __init__(self, tag_in_range, message="DELIVER TO START", uid="04A1B2C3D4E580"):
        self.tag_in_range = tag_in_range
        self.message = message
        self.uid = uid
        self.tag_reported = False
        self.outgoing = BANNER.encode()

    def update(self):
        """Print what the firmware would print right now."""
        present = self.tag_in_range()
        if present and not self.tag_reported:
            self.print_line("Tag UID:%s  NFC Forum Type 2  (NTAG215, NFC-A)" % self.uid)
            if self.message is None:
                self.print_line("  No NDEF message on tag")
            else:
                self.print_line("  [1] TEXT: " + self.message)
            self.tag_reported = True
        elif not present and self.tag_reported:
            self.print_line("Tag removed. Waiting for a tag...")
            self.tag_reported = False

    def print_line(self, line):
        self.outgoing = self.outgoing + (line + "\r\n").encode()   # Serial.println ends with \r\n

    # -- looks like a pyserial port ---------------------------------------------

    @property
    def in_waiting(self):
        self.update()
        return len(self.outgoing)

    def read(self, count):
        data = self.outgoing[:count]
        self.outgoing = self.outgoing[count:]
        return data

    def close(self):
        pass
