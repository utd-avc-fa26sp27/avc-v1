# Copyright (c) 2026 Raytheon
# Author: Hudson Green
# Contributors: N/A
# Summary: Packet system for sending/receiving data to/from an ESP32

import struct
import time

import serial

# Must match claw/claw-driver/include/packet.hpp (128 as of hudson-claw-embedded fa76f85)
MAX_PAYLOAD_BYTES = 128
PREAMBLE = b"\xAA\xAB"
HEADER_FORMAT = "<2sHHH"    # preamble, payloadSize, sequence, checksum (little-endian, no padding)
HEADER_SIZE = struct.calcsize(HEADER_FORMAT)    # 8 bytes

# Must match Serial.begin() in claw/claw-driver/src/main.cpp
DEFAULT_BAUD = 9600


def calculateChecksum(payload):
    """Sum of all bytes (wrapping at 8 bits), inverted. Matches calculateChecksum() in packet.cpp."""
    return (~sum(payload)) & 0xFF


def buildPacket(message, sequenceNo=0):
    """
    Builds a packet in the format the ESP32 expects.

    Args:
        message (str): The message to send.
        sequenceNo (int): The sequence number of the message (not yet used by the ESP32).

    Returns:
        bytes: The header followed by the null-terminated payload.
    """
    # The firmware treats the payload as a C string, so include the null terminator
    payload = message.encode("utf-8") + b"\x00"
    if len(payload) > MAX_PAYLOAD_BYTES:
        raise ValueError(f"Payload is {len(payload)} bytes; max is {MAX_PAYLOAD_BYTES}")

    header = struct.pack(HEADER_FORMAT, PREAMBLE, len(payload), sequenceNo, calculateChecksum(payload))
    return header + payload


class ClawSerial:
    """Keeps one serial connection open to the ESP32 and exchanges packets over it."""

    def __init__(self, port="/dev/ttyUSB0", baud=DEFAULT_BAUD, timeout=1.0, bootDelay=2.0):
        self.ser = serial.Serial(port, baud, timeout=timeout)
        # Opening the port resets most ESP32 dev boards; wait for it to boot
        time.sleep(bootDelay)
        self.ser.reset_input_buffer()

    def close(self):
        self.ser.close()

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()

    def sendMessage(self, message, sequenceNo=0):
        """Sends a message to the ESP32 as a packet."""
        self.ser.write(buildPacket(message, sequenceNo))
        self.ser.flush()

    def readMessage(self, timeout=1.0):
        """
        Reads the next valid packet from the ESP32.

        The firmware also prints plain text (debug output, "NAK") on the same line,
        so anything before the preamble is skipped.

        Returns:
            str | None: The payload string, or None if no valid packet arrived in time.
        """
        deadline = time.monotonic() + timeout
        buffer = b""
        while time.monotonic() < deadline:
            buffer += self.ser.read(self.ser.in_waiting or 1)

            start = buffer.find(PREAMBLE)
            if start < 0:
                buffer = buffer[-1:]    # keep a trailing 0xAA in case 0xAB comes next
                continue
            buffer = buffer[start:]
            if len(buffer) < HEADER_SIZE:
                continue

            _, size, _, checksum = struct.unpack(HEADER_FORMAT, buffer[:HEADER_SIZE])
            if size > MAX_PAYLOAD_BYTES:
                buffer = buffer[2:]     # bogus header; search past this preamble
                continue
            if len(buffer) < HEADER_SIZE + size:
                continue

            payload = buffer[HEADER_SIZE:HEADER_SIZE + size]
            if (checksum + sum(payload)) & 0xFF != 0xFF:
                buffer = buffer[2:]
                continue

            return payload.split(b"\x00", 1)[0].decode("utf-8", errors="replace")
        return None

    def command(self, message, sequenceNo=0, timeout=1.0):
        """Sends a message and returns the ESP32's reply (or None on timeout)."""
        self.sendMessage(message, sequenceNo)
        return self.readMessage(timeout)


if __name__ == "__main__":
    with ClawSerial() as claw:
        print(claw.command("open"))
        time.sleep(1)
        print(claw.command("close"))
