"""Pi sender (nlp-pi/link.py) -> I2C voice source -> voice adapter -> hub commands."""
import json
import os
import sys

from command_center.adapters.i2c_voice_source import I2cVoiceSource
from command_center.adapters.voice_adapter import VoiceAdapter
from command_center.mission_config import MissionConfig, to_field_config
from command_center.types import CubeColor

sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "nlp-pi"))
import link  # noqa: E402


class FakeClient:
    def __init__(self):
        self.sent = []

    def publish(self, topic, payload, qos):
        self.sent.append(payload)

        class Done:
            def wait_for_publish(self):
                pass
        return Done()


def sender():
    s = link.Sender.__new__(link.Sender)
    s.client, s.topic, s.gap_s = FakeClient(), "pi/data", 0
    return s


def deliver(packets):
    voice = VoiceAdapter(field=to_field_config(MissionConfig()), interpreter=lambda text: None,
                         log=lambda line: None, background=False)
    queue = iter(json.loads(p) for p in packets)
    source = I2cVoiceSource(voice, read_packet=lambda: next(queue, None), log=lambda line: None)
    while source.poll_once():
        pass
    voice.understand_waiting()
    return voice.get_commands(0)


def test_sentence_reaches_hub():
    s = sender()
    s.send([{"cmd": "avoid_region", "region": "NE"}, {"cmd": "retrieve", "color": "blue", "region": None}])
    s.send([{"cmd": "arm"}])
    kinds = [c["kind"] for c in deliver(s.client.sent)]
    assert kinds == ["avoid", "target", "start"]


def test_abort_goes_first_and_once():
    s = sender()
    s.send([{"cmd": "retrieve", "color": "red", "region": None}, {"cmd": "abort", "stealth": True}])
    assert json.loads(s.client.sent[0])["cmd"] == "abort"
    out = deliver(s.client.sent)
    assert out[0] == {"kind": "abort"}
    assert [c["kind"] for c in out].count("abort") == 1
    assert {"kind": "target", "color": CubeColor.RED} in out


def test_every_packet_fits_the_i2c_buffer():
    s = sender()
    s.send([{"cmd": "route_constraint", "stay_in": "NE_corner", "until": "NW_corner"},
            {"cmd": "set_field_size", "width": 12.192, "length": 13.716000000000001, "unit": "m"},
            {"cmd": "location_hint", "color": "yellow", "region": "SW_corner"}])
    assert all(len(p.encode()) <= link.MAX_BYTES for p in s.client.sent)
