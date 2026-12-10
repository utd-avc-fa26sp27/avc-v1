"""Jetson: voice from the Pi opens and closes the REAL claw. Nothing else moves.

    Pi (ptt_leader.py --send): "open the claw" / "close the claw"
      -> MQTT pi/data -> ESP32 bridge (Wi-Fi) -> I2C 0x08 -> THIS -> claw ESP32 (serial)

Run from the repo root on the Jetson:

    python3 nlp-jetson/voice_claw_demo.py --claw /dev/ttyUSB0          # via the ESP32 bridge (I2C)
    python3 nlp-jetson/voice_claw_demo.py --claw /dev/ttyUSB0 --mqtt 172.20.10.5
                                                  # backup: straight from the Pi's broker over Wi-Fi
    python3 nlp-jetson/voice_claw_demo.py --fake-claw                   # no claw attached: just print

Which /dev/ttyUSB* is the claw: unplug it, `ls /dev/ttyUSB*`, plug it in, look again.
The bridge ESP32's USB (if plugged into the Jetson) is only its log/power.
Every other command (retrieve, abort, ...) is printed, not acted on.
Needs: smbus2 (I2C) and pyserial (claw); paho-mqtt only for --mqtt.
"""
import argparse
import json
import os
import queue
import sys
import threading
import time

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)


def stamp(line):
    print(time.strftime("%H:%M:%S ") + line, flush=True)


class FakeClaw:
    def send_open(self, now):
        stamp("  [fake claw] OPEN")

    def send_close(self, now):
        stamp("  [fake claw] CLOSE")

    def get_state(self, now):
        return "FAKE"


def i2c_packets(bus_number, poll_s=0.1):
    """Packets from the ESP32 bridge, using the team's reader (nlp-jetson/jetson_i2c_rx.py)."""
    from command_center.adapters.i2c_voice_source import load_i2c_module

    rx = load_i2c_module()
    with rx.SMBus(bus_number) as bus:
        stamp(f"listening on I2C bus {bus_number}, ESP32 at 0x{rx.ESP32_ADDR:02x}")
        while True:
            packet = rx.read_command(bus)
            if packet:
                yield packet
            time.sleep(poll_s)


def mqtt_packets(host, topic="pi/data"):
    """Backup path: the Pi's MQTT broker directly (Jetson on the same Wi-Fi)."""
    import paho.mqtt.client as mqtt

    inbox = queue.Queue()
    client = mqtt.Client(mqtt.CallbackAPIVersion.VERSION1) if hasattr(mqtt, "CallbackAPIVersion") else mqtt.Client()
    client.on_connect = lambda c, u, f, rc: (c.subscribe(topic, qos=1), stamp(f"MQTT connected to {host}, topic {topic}"))
    client.on_message = lambda c, u, msg: inbox.put(msg.payload)
    client.connect(host, 1883, 30)
    client.loop_start()
    while True:
        try:
            yield json.loads(inbox.get())
        except ValueError:
            stamp("bad JSON from MQTT, ignored")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--claw", default="/dev/ttyUSB0", help="claw ESP32 serial port")
    ap.add_argument("--fake-claw", action="store_true", help="no claw attached: only print")
    ap.add_argument("--bus", type=int, default=1, help="I2C bus (header pins 3/5 = bus 1)")
    ap.add_argument("--mqtt", metavar="PI_IP", help="read from the Pi's MQTT broker instead of I2C")
    args = ap.parse_args()

    if args.fake_claw:
        claw = FakeClaw()
    else:
        from command_center.adapters.claw_adapter import ClawAdapter
        stamp(f"opening claw on {args.claw} (the board resets; ~2 s)...")
        claw = ClawAdapter.open(args.claw)

    events = queue.Queue()
    source = mqtt_packets(args.mqtt) if args.mqtt else i2c_packets(args.bus)

    def pump():
        try:
            for packet in source:
                events.put(packet)
        except Exception as error:  # noqa: BLE001
            events.put({"_error": repr(error)})

    threading.Thread(target=pump, daemon=True).start()
    stamp("ready. On the Pi: python3 nlp-pi/ptt_leader.py --send, then say \"open the claw\" / \"close the claw\"")

    last_state = None
    seen = set()
    try:
        while True:
            now = time.monotonic()
            try:
                packet = events.get(timeout=0.05)
            except queue.Empty:
                packet = None
            if packet is not None:
                if "_error" in packet:
                    stamp("link error: " + packet["_error"])
                    return
                key = (packet.get("seq"), packet.get("n"))
                if packet.get("seq") is not None and key in seen:
                    continue
                seen.add(key)
                stamp("received: " + json.dumps(packet))
                if packet.get("cmd") == "claw" and packet.get("action") == "open":
                    claw.send_open(now)
                elif packet.get("cmd") == "claw" and packet.get("action") == "close":
                    claw.send_close(now)
                else:
                    stamp("  (not a claw command; printed only)")
            state = claw.get_state(now)
            if state != last_state:
                stamp(f"claw: {state}")
                last_state = state
    except KeyboardInterrupt:
        stamp("stopped")


if __name__ == "__main__":
    main()
