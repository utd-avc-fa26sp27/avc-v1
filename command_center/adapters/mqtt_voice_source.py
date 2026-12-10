"""MQTT voice source: the leader's voice from the ground Pi, straight over Wi-Fi.

Same job as i2c_voice_source.py, without the ESP32 -> I2C hop, so any computer on
the Pi's network (a laptop, or the Jetson) can run the mission from the leader's voice:

    mic -> Pi (Whisper + LLM, nlp-pi/ptt_leader.py --send) -> MQTT "pi/data" -> THIS
        -> voice adapter -> hub

Each message is one command already in the NLP format (nlp-pi/link.py), e.g.
    {"seq": 1796..., "n": 0, "of": 1, "cmd": "retrieve", "color": "red", "region": null}
seq/n/of are ignored here; repeats (same seq and n) are dropped.

Never blocks the hub: paho runs its own network thread and this only calls
voice.hear_commands(), which returns at once. paho-mqtt is imported in start(),
so this file imports anywhere.

    listener = MqttVoiceSource(voice, host="wormpi-desktop.local")
    listener.start()
    ...
    listener.stop()
"""

from __future__ import annotations

import json


class MqttVoiceSource:
    """Subscribes to the Pi's command topic and hands each command to the voice adapter."""

    def __init__(self, voice, host="wormpi-desktop.local", port=1883, topic="pi/data", log=print):
        self.voice = voice
        self.host = host
        self.port = port
        self.topic = topic
        self.log = log
        self.client = None
        self.seen = set()
        self.packets_received = 0

    def start(self):
        import paho.mqtt.client as mqtt

        if hasattr(mqtt, "CallbackAPIVersion"):
            self.client = mqtt.Client(mqtt.CallbackAPIVersion.VERSION1)
        else:
            self.client = mqtt.Client()
        self.client.on_connect = self.on_connect
        self.client.on_message = self.on_message
        # host may be a comma-separated list, tried in order (name, IPv4, IPv6...)
        error = None
        for host in [h.strip() for h in self.host.split(",") if h.strip()]:
            try:
                self.client.connect(host, self.port, 30)
                self.host = host
                break
            except OSError as e:
                error = e
                self.log("voice: MQTT broker not reachable at " + host + " (" + str(e) + ")")
        else:
            raise error if error else OSError("no MQTT broker host given")
        self.client.loop_start()

    def on_connect(self, client, userdata, flags, rc):
        client.subscribe(self.topic, qos=1)
        self.log("voice: listening for the leader on MQTT %s:%d (%s)" % (self.host, self.port, self.topic))

    def on_message(self, client, userdata, message):
        self.handle(message.payload)

    def handle(self, payload):
        """One MQTT message. Returns True if it was passed on."""
        try:
            packet = json.loads(payload)
        except ValueError:
            self.log("voice: MQTT message is not JSON, ignored: " + repr(payload[:60]))
            return False
        if not isinstance(packet, dict):
            return False
        key = (packet.get("seq"), packet.get("n"))
        if packet.get("seq") is not None:
            if key in self.seen:
                return False
            self.seen.add(key)
        self.packets_received = self.packets_received + 1
        self.voice.hear_commands([packet], source="mqtt")
        return True

    def stop(self):
        if self.client is not None:
            self.client.loop_stop()
            self.client.disconnect()
