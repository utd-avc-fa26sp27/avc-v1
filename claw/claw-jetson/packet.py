# Copyright (c) 2026 Raytheon
# Author: Sriram Lakamsani
# Contributors: Hudson Green
# Summary: Packet system for sending/receiving data to/from an ESP32

import struct
import time

import serial

# Must match claw/claw-driver/include/packet.hpp
MAX_PAYLOAD_BYTES = 128 - 8   # 128-byte packet minus the 8-byte header
PREAMBLE = b"\xAA\xAB"

# Must match Serial.begin() in claw/claw-driver/src/main.cpp
DEFAULT_BAUD = 9600


def calculateChecksum(payload):
    """Sum of all bytes (wrapping at 8 bits), inverted. Matches calculateChecksum() in packet.cpp."""
    return (~sum(payload)) & 0xFF


class PacketHeader:
    """The 8-byte header in front of every packet. Mirrors struct PacketHeader in packet.hpp."""

    FORMAT = "<2sHHH"   # preamble, payloadSize, sequence, checksum (little-endian, no padding)
    SIZE = struct.calcsize(FORMAT)  # 8 bytes

    def __init__(self, payloadSize=0, sequence=0, checksum=0):
        self.payloadSize = payloadSize
        self.sequence = sequence    # not implemented by the ESP32
        self.checksum = checksum    # 16-bit field, but only the low byte is used

    def toBytes(self):
        return struct.pack(self.FORMAT, PREAMBLE, self.payloadSize, self.sequence, self.checksum)

    @classmethod
    def fromBytes(cls, data):
        """Parses a header from at least SIZE bytes starting with the preamble."""
        preamble, payloadSize, sequence, checksum = struct.unpack(cls.FORMAT, data[:cls.SIZE])
        if preamble != PREAMBLE:
            raise ValueError("Header does not start with the preamble")
        return cls(payloadSize, sequence, checksum)


class Packet:
    """A header plus payload. Mirrors class Packet in packet.hpp."""

    def __init__(self, payload=b"", sequence=0):
        if len(payload) > MAX_PAYLOAD_BYTES:
            raise ValueError(f"Payload is {len(payload)} bytes; max is {MAX_PAYLOAD_BYTES}")
        self.payload = bytes(payload)
        self.header = PacketHeader(len(self.payload), sequence, calculateChecksum(self.payload))

    @classmethod
    def fromString(cls, message, sequence=0):
        # The firmware treats the payload as a C string, so include the null terminator
        return cls(message.encode("utf-8") + b"\x00", sequence)

    def toBytes(self):
        return self.header.toBytes() + self.payload

    def validateChecksum(self):
        # stored checksum + sum(payload) == 0xFF when nothing was corrupted
        return (self.header.checksum + sum(self.payload)) & 0xFF == 0xFF

    def getPayloadString(self):
        # Like the C++ char* cast: stop at the first null terminator
        return self.payload.split(b"\x00", 1)[0].decode("utf-8", errors="replace")


class PacketParser:
    """
    Pulls packets out of a stream of incoming bytes.

    The firmware also prints plain text (debug output, "NAK") on the same line,
    so anything before a preamble is skipped, as are packets with a bad size or checksum.
    """

    def __init__(self):
        self.buffer = b""

    def feed(self, data):
        self.buffer += data

    def nextPacket(self):
        """Returns the next valid Packet in the buffer, or None if a full one hasn't arrived yet."""
        while True:
            start = self.buffer.find(PREAMBLE)
            if start < 0:
                self.buffer = self.buffer[-1:]  # keep a trailing 0xAA in case 0xAB comes next
                return None
            self.buffer = self.buffer[start:]
            if len(self.buffer) < PacketHeader.SIZE:
                return None

            header = PacketHeader.fromBytes(self.buffer)
            if header.payloadSize > MAX_PAYLOAD_BYTES:
                self.buffer = self.buffer[len(PREAMBLE):]   # bogus header; search past this preamble
                continue
            end = PacketHeader.SIZE + header.payloadSize
            if len(self.buffer) < end:
                return None

            packet = Packet(self.buffer[PacketHeader.SIZE:end], header.sequence)
            packet.header = header
            if not packet.validateChecksum():
                self.buffer = self.buffer[len(PREAMBLE):]
                continue

            self.buffer = self.buffer[end:]
            return packet


class ClawSerial:
    """Keeps one serial connection open to the ESP32 and exchanges packets over it."""

    def __init__(self, port="/dev/ttyUSB0", baud=DEFAULT_BAUD, timeout=1.0, bootDelay=2.0):
        self.ser = serial.Serial(port, baud, timeout=timeout)
        self.parser = PacketParser()
        # Opening the port resets most ESP32 dev boards; wait for it to boot
        time.sleep(bootDelay)
        self.ser.reset_input_buffer()

    def close(self):
        self.ser.close()

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()

    def sendPacket(self, packet):
        self.ser.write(packet.toBytes())
        self.ser.flush()

    def readPacket(self, timeout=1.0):
        """Returns the next valid Packet from the ESP32, or None if none arrived in time."""
        deadline = time.monotonic() + timeout
        while True:
            packet = self.parser.nextPacket()
            if packet is not None:
                return packet
            if time.monotonic() >= deadline:
                return None
            self.parser.feed(self.ser.read(self.ser.in_waiting or 1))

    def sendMessage(self, message, sequenceNo=0):
        """Sends a message to the ESP32 as a packet."""
        self.sendPacket(Packet.fromString(message, sequenceNo))

    def readMessage(self, timeout=1.0):
        """Returns the next payload string from the ESP32, or None if none arrived in time."""
        packet = self.readPacket(timeout)
        return packet.getPayloadString() if packet is not None else None

    def command(self, message, sequenceNo=0, timeout=1.0):
        """Sends a message and returns the ESP32's reply (or None on timeout)."""
        self.sendMessage(message, sequenceNo)
        return self.readMessage(timeout)


if __name__ == "__main__":
    import sys

    # Usage: python packet.py [port]   (e.g. /dev/cu.usbserial-0001 on macOS)
    port = sys.argv[1] if len(sys.argv) > 1 else "/dev/ttyUSB0"
    with ClawSerial(port) as claw:
        print(claw.command("open"))
        time.sleep(1)
        print(claw.command("close"))
