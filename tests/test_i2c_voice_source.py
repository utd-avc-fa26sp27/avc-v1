"""Tests for the I2C voice source: no I2C hardware needed.

The team's real read_command() (nlp-jetson/jetson_i2c_rx.py) runs against a
fake I2C bus, so their packet parsing is tested too.
"""

import json
import sys
import time
import types

import pytest

from command_center.adapters.i2c_voice_source import I2cVoiceSource, load_i2c_module
from command_center.adapters.voice_adapter import VoiceAdapter
from command_center.types import CubeColor
from nlp.llm_intent import Interpretation


class RecordingVoice:
    def __init__(self):
        self.received = []

    def hear_commands(self, commands, source="packet"):
        self.received.append((commands, source))


def packets_from(*packets):
    """A read function that returns these packets, then None forever."""
    remaining = list(packets)

    def read():
        if remaining:
            return remaining.pop(0)
        return None

    return read


# -- the listener ----------------------------------------------------------------------


def test_each_packet_goes_to_the_voice_adapter_as_i2c():
    voice = RecordingVoice()
    source = I2cVoiceSource(voice, read_packet=packets_from({"cmd": "arm"}), log=lambda line: None)
    assert source.poll_once() is True
    assert voice.received == [([{"cmd": "arm"}], "i2c")]


def test_empty_reads_send_nothing():
    voice = RecordingVoice()
    source = I2cVoiceSource(voice, read_packet=packets_from(), log=lambda line: None)
    assert source.poll_once() is False
    assert voice.received == []


def test_a_failing_read_is_logged_and_listening_continues():
    voice = RecordingVoice()
    calls = []

    def flaky():
        calls.append(1)
        if len(calls) == 1:
            raise OSError("bus error")
        return {"cmd": "arm"}

    lines = []
    source = I2cVoiceSource(voice, read_packet=flaky, log=lines.append)
    assert source.poll_once() is False
    assert source.poll_once() is True
    assert any("I2C read failed" in line for line in lines)


def test_background_thread_delivers_and_stops():
    voice = RecordingVoice()
    source = I2cVoiceSource(voice, read_packet=packets_from({"cmd": "arm"}, {"cmd": "abort"}),
                            poll_interval=0.01, log=lambda line: None)
    source.start()
    deadline = time.monotonic() + 2.0
    while len(voice.received) < 2 and time.monotonic() < deadline:
        time.sleep(0.01)
    source.stop()
    assert [commands[0]["cmd"] for commands, _ in voice.received] == ["arm", "abort"]


def test_spoken_keywords_reach_the_hub_commands():
    """Packet -> listener -> real voice adapter -> hub commands."""
    voice = VoiceAdapter(interpreter=lambda text: Interpretation(text, [], "none", 0.0),
                         log=lambda line: None, background=False)
    source = I2cVoiceSource(voice, log=lambda line: None, read_packet=packets_from(
        {"cmd": "retrieve", "color": "red", "region": None},   # "go"
        {"cmd": "arm"}))                                       # "on"
    source.poll_once()
    source.poll_once()
    voice.understand_waiting()
    assert voice.get_commands(0.0) == [{"kind": "target", "color": CubeColor.RED},
                                       {"kind": "start"}]


# -- the team's read_command() against a fake I2C bus --------------------------------


class FakeMessage:
    def __init__(self, address, length):
        self.address = address
        self.data = bytes(length)

    def __bytes__(self):
        return self.data


class FakeBus:
    """Answers each read with the next queued 128-byte buffer."""

    def __init__(self, buffers):
        self.buffers = list(buffers)

    def i2c_rdwr(self, message):
        raw = self.buffers.pop(0) if self.buffers else b""
        message.data = raw.ljust(len(message.data), b"\x00")


@pytest.fixture
def team_i2c_module(monkeypatch):
    """Load jetson_i2c_rx.py with a fake smbus2 (no I2C hardware or library)."""
    fake_smbus2 = types.ModuleType("smbus2")
    fake_smbus2.SMBus = FakeBus
    fake_smbus2.i2c_msg = types.SimpleNamespace(read=FakeMessage)
    monkeypatch.setitem(sys.modules, "smbus2", fake_smbus2)
    return load_i2c_module()


def test_team_reader_parses_a_packet(team_i2c_module):
    bus = FakeBus([json.dumps({"cmd": "abort", "stealth": False}).encode()])
    assert team_i2c_module.read_command(bus) == {"cmd": "abort", "stealth": False}


def test_team_reader_ignores_an_idle_bus(team_i2c_module):
    bus = FakeBus([b"\xff" * 128])
    assert team_i2c_module.read_command(bus) is None


def test_team_reader_through_the_listener_to_the_adapter(team_i2c_module):
    bus = FakeBus([json.dumps({"cmd": "arm"}).encode()])
    voice = RecordingVoice()
    source = I2cVoiceSource(voice, read_packet=lambda: team_i2c_module.read_command(bus),
                            log=lambda line: None)
    source.poll_once()
    assert voice.received == [([{"cmd": "arm"}], "i2c")]
