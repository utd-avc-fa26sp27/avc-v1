"""Ground -> drone voice link: packets in, hub commands out."""
import json
import os
import sys

from command_center.adapters.remote_voice_adapter import RemoteVoiceAdapter
from command_center.fakes import FakeCamera, FakeClaw, FakeFlight, FakePayload
from command_center.hub import Hub, Modules, State
from command_center.mission_config import MissionConfig, home_position, to_field_config
from command_center.mission_setup import build_search
from command_center.types import CubeColor

sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(__file__)), "nlp-pi"))
import link  # noqa: E402


def adapter():
    lines = []
    voice = RemoteVoiceAdapter(source=None, field=to_field_config(MissionConfig()),
                               log=lines.append, listen=False)
    return voice, lines


def p(seq, n, **cmd):
    return {"seq": seq, "n": n, "of": 1, **cmd}


def test_retrieve_becomes_target():
    voice, _ = adapter()
    voice.receive(p(1, 0, cmd="retrieve", color="blue", region=None))
    assert voice.get_commands(0) == [{"kind": "target", "color": CubeColor.BLUE}]


def test_repeats_are_dropped():
    voice, _ = adapter()
    packet = p(1, 0, cmd="retrieve", color="red", region=None)
    voice.receive(packet)
    voice.receive(dict(packet))
    assert len(voice.get_commands(0)) == 1


def test_same_command_new_sentence_is_kept():
    voice, _ = adapter()
    voice.receive(p(1, 0, cmd="abort", stealth=False))
    voice.receive(p(2, 0, cmd="abort", stealth=False))
    assert voice.get_commands(0) == [{"kind": "abort"}, {"kind": "abort"}]


def test_avoid_zones_accumulate():
    voice, _ = adapter()
    voice.receive(p(1, 0, cmd="avoid_region", region="NE"))
    voice.receive(p(2, 0, cmd="avoid_region", region="NW"))
    out = voice.get_commands(0)
    assert [c["kind"] for c in out] == ["avoid", "avoid"]
    assert len(out[0]["zones"]) == 1 and len(out[1]["zones"]) == 2


def test_arm_is_start_and_locks_field():
    voice, lines = adapter()
    voice.receive(p(1, 0, cmd="arm"))
    voice.receive(p(2, 0, cmd="set_start_corner", corner="NE"))
    assert voice.get_commands(0) == [{"kind": "start"}]
    assert any("only before takeoff" in line for line in lines)


def test_packets_without_seq_and_junk():
    voice, lines = adapter()
    voice.receive({"cmd": "abort", "stealth": False})      # keyword spotter format
    voice.receive({"cmd": "kws", "word": "nine"})          # not a mission command
    voice.receive({"cmd": "retrieve", "color": "green"})   # bad color
    voice.receive("garbage")
    assert voice.get_commands(0) == [{"kind": "abort"}]
    assert len(lines) >= 3


class ListSource:
    def __init__(self, packets):
        self.items = packets

    def packets(self):
        return iter(self.items)


def test_listener_thread_and_hub_start():
    flight = FakeFlight()
    config = MissionConfig()
    voice = RemoteVoiceAdapter(ListSource([
        p(1, 0, cmd="retrieve", color="red", region=None),
        p(2, 0, cmd="arm"),
    ]), field=to_field_config(config), log=lambda line: None)
    voice.listener.join(timeout=2)
    hub = Hub(Modules(search=build_search(config), pose_source=flight,
                      camera=FakeCamera(flight, [(CubeColor.RED, 5.0, 3.0)], home=home_position(config)),
                      voice=voice, flight=flight, claw=FakeClaw(), payload=FakePayload()),
              config, log=lambda line: None)
    for i in range(40):
        hub.tick(i * 0.1)
    assert hub.target_color == CubeColor.RED
    assert hub.state != State.STANDBY


class FakeClient:
    def __init__(self):
        self.sent = []

    def publish(self, topic, payload, qos):
        self.sent.append(payload)

        class Done:
            def wait_for_publish(self):
                pass
        return Done()


def make_sender():
    sender = link.Sender.__new__(link.Sender)
    sender.client, sender.topic, sender.gap_s = FakeClient(), "pi/data", 0
    return sender


def test_sender_round_trip_abort_first_and_small():
    sender = make_sender()
    cmds = [{"cmd": "avoid_region", "region": "SW"}, {"cmd": "abort", "stealth": True},
            {"cmd": "route_constraint", "stay_in": "NE_corner", "until": "NW_corner"},
            {"cmd": "set_field_size", "width": 12.192, "length": 13.716000000000001, "unit": "m"}]
    packets = sender.send(cmds)
    assert json.loads(packets[0])["cmd"] == "abort"
    assert all(len(pk.encode()) <= link.MAX_BYTES for pk in packets)
    voice, _ = adapter()
    for pk in packets:
        voice.receive(json.loads(pk))
    assert voice.get_commands(0)[0] == {"kind": "abort"}
