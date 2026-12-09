"""Send interpreted commands from the Pi to the drone.

Each command goes out as its own JSON packet on the MQTT topic the ESP32
bridge forwards to the Jetson (same topic as kws_server.py):

    {"seq":1733260000123,"n":0,"of":2,"cmd":"avoid_region","region":"SW"}

seq = one id per sentence (milliseconds since 1970, so it stays unique if the
Pi restarts), n/of = place in the sentence. On the Jetson,
command_center/adapters/i2c_voice_source.py reads each packet and hands it to
VoiceAdapter.hear_commands(), which ignores seq/n/of.
Packets must fit the ESP32's 128-byte I2C buffer. An abort is always sent first.
"""
import json
import time

MAX_BYTES = 127   # 128-byte buffer; keep a byte spare for a terminator


class Sender:
    def __init__(self, host="localhost", port=1883, topic="pi/data", gap_s=0.3):
        import paho.mqtt.client as mqtt

        if hasattr(mqtt, "CallbackAPIVersion"):
            self.client = mqtt.Client(mqtt.CallbackAPIVersion.VERSION1)
        else:
            self.client = mqtt.Client()
        self.client.connect(host, port, 30)
        self.client.loop_start()
        self.topic = topic
        self.gap_s = gap_s   # the Jetson polls the ESP32 every 0.1 s; don't overwrite unread packets

    def send(self, commands):
        """Publish one sentence's commands. Returns the packets sent."""
        ordered = sorted(commands, key=lambda c: c.get("cmd") != "abort")
        seq = int(time.time() * 1000)
        sent = []
        for n, command in enumerate(ordered):
            command = {k: round(v, 3) if isinstance(v, float) else v for k, v in command.items()}
            packet = json.dumps({"seq": seq, "n": n, "of": len(ordered), **command}, separators=(",", ":"))
            if len(packet.encode()) > MAX_BYTES:
                raise ValueError(f"packet too big for the I2C buffer ({len(packet)} B): {packet}")
            if n:
                time.sleep(self.gap_s)
            self.client.publish(self.topic, packet, qos=1).wait_for_publish()
            sent.append(packet)
        return sent

    def close(self):
        self.client.loop_stop()
        self.client.disconnect()
