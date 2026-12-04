"""I2C voice source: feeds the BrainChip keyword path into the voice adapter.

The path, end to end (see nlp-pi/README.md):

    mic -> Pi + BrainChip AKD1000 (one keyword: "stop", "on", "go", ...)
        -> MQTT -> ESP32 (Wi-Fi) -> I2C address 0x08 -> Jetson -> THIS -> voice adapter -> hub

Each packet is a small JSON command already in the NLP format:
    "stop" -> {"cmd": "abort", "stealth": false}
    "on"   -> {"cmd": "arm"}                                   (hub: start)
    "go"   -> {"cmd": "retrieve", "color": "red", "region": null}
    other  -> {"cmd": "kws", "word": "left"}                  (logged, not sent)

Inside: nlp-jetson/jetson_i2c_rx.py's read_command(bus), used as-is. Its
folder name has a hyphen, so it's loaded by file path (same as packet.py for
the claw). smbus2 (the I2C library) is only imported when the listener
starts, so this file imports on any laptop.

Never blocks the hub: the listener runs on its own background thread and
only calls voice.hear_commands(), which returns at once.

    listener = I2cVoiceSource(voice)     # on the Jetson
    listener.start()
    ...
    listener.stop()
"""

from __future__ import annotations

import importlib.util
import os
import threading

I2C_RX_PATH = os.path.join(
    os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))),
    "nlp-jetson", "jetson_i2c_rx.py",
)


def load_i2c_module(path=I2C_RX_PATH):
    """Load the team's jetson_i2c_rx.py (needs smbus2, so only on the Jetson)."""
    spec = importlib.util.spec_from_file_location("jetson_i2c_rx", path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


class I2cVoiceSource:
    """Polls the I2C bus for command packets and hands them to the voice adapter.

    voice: the VoiceAdapter (anything with hear_commands(list, source)).
    read_packet: function returning one packet dict or None. Leave it out on
        the Jetson to use the team's read_command() on I2C bus `bus_number`.
        Tests pass a fake.
    poll_interval: seconds between reads (the team's script uses 0.1).
    """

    def __init__(self, voice, read_packet=None, bus_number=1, poll_interval=0.1, log=print):
        self.voice = voice
        self.read_packet = read_packet
        self.bus_number = bus_number
        self.poll_interval = poll_interval
        self.log = log
        self.bus = None
        self.thread = None
        self.stopping = threading.Event()
        self.packets_received = 0

    def start(self):
        """Open the I2C bus (if needed) and start listening in the background."""
        if self.read_packet is None:
            module = load_i2c_module()
            self.bus = module.SMBus(self.bus_number)

            def read_from_bus():
                return module.read_command(self.bus)

            self.read_packet = read_from_bus
            self.log("voice: listening for BrainChip commands on I2C bus %d" % self.bus_number)
        self.thread = threading.Thread(target=self.listen, name="voice-i2c", daemon=True)
        self.thread.start()

    def poll_once(self):
        """Read one packet and pass it on. Returns True if there was one."""
        try:
            packet = self.read_packet()
        except Exception as error:     # a bad read must never kill the listener
            self.log("voice: I2C read failed: " + repr(error))
            return False
        if not packet:
            return False
        self.packets_received = self.packets_received + 1
        self.voice.hear_commands([packet], source="i2c")
        return True

    def listen(self):
        while not self.stopping.is_set():
            self.poll_once()
            self.stopping.wait(self.poll_interval)

    def stop(self):
        self.stopping.set()
        if self.thread is not None:
            self.thread.join(timeout=1.0)
        if self.bus is not None:
            self.bus.close()
