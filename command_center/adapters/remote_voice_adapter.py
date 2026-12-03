"""Voice slot for the drone: commands interpreted on the ground arrive as packets.

The ground station (Pi: push-to-talk -> Whisper -> LLM, nlp-pi/ptt_leader.py)
sends each NLP command as one small JSON packet:

    {"seq": 1733260000123, "n": 0, "of": 2, "cmd": "avoid_region", "region": "SW"}
    {"seq": 1733260000123, "n": 1, "of": 2, "cmd": "retrieve", "color": "blue", "region": null}

seq is one id per sentence, n/of the command's place in it. Packets are kept
under 128 bytes, the ESP32 I2C buffer. Older packets without seq (e.g. the
keyword spotter's {"cmd": "abort", "stealth": false}) are accepted too.

This adapter reads packets from a source on its own thread, drops repeats
(same seq and n), and turns each command into hub commands with
VoiceAdapter.translate(): the same conversion, zone math, field locks and
logging as when the LLM runs on board. get_commands() never waits.

Sources:
    I2CSource   ESP32 at 0x08 on the Jetson's I2C bus 1 (what works today:
                Pi -> MQTT -> ESP32 over Wi-Fi -> I2C -> Jetson)
    MQTTSource  subscribe to the Pi's broker directly, if the Jetson is on
                the same Wi-Fi (skips the ESP32 and the 128-byte limit)
    any object with packets() -> iterator of dicts (tests use a list)
"""

from __future__ import annotations

import json
import queue
import threading
import time
from collections import OrderedDict

from command_center.adapters.voice_adapter import VoiceAdapter

KNOWN = {"retrieve", "arm", "abort", "avoid_region", "set_start_corner", "set_field_size",
         "location_hint", "route_constraint"}
MAX_REMEMBERED = 256   # recent (seq, n) pairs kept for dropping repeats


class RemoteVoiceAdapter(VoiceAdapter):
    """Hub voice slot fed by packets from the ground station."""

    def __init__(self, source, field=None, log=print, listen=True):
        super().__init__(field=field, interpreter=lambda text: None, log=log, background=False)
        self.source = source
        self.seen = OrderedDict()
        self.received = []          # every accepted packet, for logs and tests
        self.listener = None
        if listen:
            self.listener = threading.Thread(target=self.listen, name="remote-voice", daemon=True)
            self.listener.start()

    def listen(self):
        while True:
            try:
                for packet in self.source.packets():
                    self.receive(packet)
                return
            except Exception as error:  # a dead listener would leave the drone deaf
                self.log("voice: link error, retrying in 1 s: " + repr(error))
                time.sleep(1.0)

    def receive(self, packet):
        """Handle one packet. Returns the hub commands it produced (also queued)."""
        if not isinstance(packet, dict) or "cmd" not in packet:
            self.log("voice: ignored packet (no cmd): " + repr(packet))
            return []
        if "seq" in packet:
            key = (packet["seq"], packet.get("n", 0))
            if key in self.seen:
                return []
            self.seen[key] = True
            if len(self.seen) > MAX_REMEMBERED:
                self.seen.popitem(last=False)

        command = {k: v for k, v in packet.items() if k not in ("seq", "n", "of")}
        if command["cmd"] not in KNOWN:
            self.log("voice: ignored packet (not a mission command): " + json.dumps(command))
            return []
        self.received.append(packet)
        if command["cmd"] == "arm":
            self.start_sent = True
        try:
            commands, notes = self.translate([command])
        except (KeyError, ValueError, TypeError) as error:
            self.log("voice: bad packet " + json.dumps(command) + ": " + repr(error))
            return []
        self.log("voice: received " + json.dumps(packet) + " -> " + str(commands))
        for note in notes:
            self.log("voice: " + note)
        for hub_command in commands:
            self.ready.put(hub_command)
        return commands


class I2CSource:
    """Packets from the ESP32 bridge (same protocol as nlp-jetson/jetson_i2c_rx.py)."""

    def __init__(self, bus=1, address=0x08, length=128, poll_s=0.1, log=print):
        self.bus_number = bus
        self.address = address
        self.length = length
        self.poll_s = poll_s
        self.log = log

    def packets(self):
        from smbus2 import SMBus, i2c_msg   # Jetson only

        with SMBus(self.bus_number) as bus:
            last = None
            while True:
                packet = self.read(bus, i2c_msg)
                # The ESP32 may hand back the same buffer on every poll; packets
                # without seq can't be told apart, so skip back-to-back copies.
                if packet is not None and packet != last:
                    yield packet
                last = packet if packet is not None else last
                time.sleep(self.poll_s)

    def read(self, bus, i2c_msg):
        msg = i2c_msg.read(self.address, self.length)
        try:
            bus.i2c_rdwr(msg)
        except OSError as error:
            self.log("voice: i2c bus error: " + repr(error))
            return None
        raw = bytes(msg)
        if not any(b not in (0x00, 0xFF) for b in raw):
            return None
        text = raw.decode("utf-8", errors="ignore")
        start, end = text.find("{"), text.rfind("}")
        if start == -1 or end <= start:
            return None
        try:
            return json.loads(text[start:end + 1])
        except ValueError:
            self.log("voice: i2c bad json: " + repr(raw[:64]))
            return None


class MQTTSource:
    """Packets straight from the Pi's MQTT broker."""

    def __init__(self, host, port=1883, topic="pi/data", log=print):
        self.host, self.port, self.topic, self.log = host, port, topic, log

    def packets(self):
        import paho.mqtt.client as mqtt

        inbox = queue.Queue()
        if hasattr(mqtt, "CallbackAPIVersion"):
            client = mqtt.Client(mqtt.CallbackAPIVersion.VERSION1)
        else:
            client = mqtt.Client()
        client.on_connect = lambda c, userdata, flags, rc: c.subscribe(self.topic, qos=1)
        client.on_message = lambda c, userdata, msg: inbox.put(msg.payload)
        client.connect(self.host, self.port, 30)
        client.loop_start()
        try:
            while True:
                payload = inbox.get()
                try:
                    yield json.loads(payload)
                except ValueError:
                    self.log("voice: mqtt bad json: " + repr(payload[:64]))
        finally:
            client.loop_stop()
