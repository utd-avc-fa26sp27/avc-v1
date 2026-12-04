"""Jetson: the leader's voice from the Pi drives a simulated mission (no window).

Real: RemoteVoiceAdapter + link, hub, Search. Simulated: flight, camera, claw, NFC.
Run from the repo root on the Jetson:

    python3 nlp-jetson/voice_link_demo.py                         # via ESP32 on I2C bus 1
    python3 nlp-jetson/voice_link_demo.py --source mqtt --broker 172.20.10.5   # Pi's broker directly
    python3 nlp-jetson/voice_link_demo.py --listen-only          # no hub, no flight: just print
                                                                 # what arrives (link test)

Then on the Pi: python3 nlp-pi/ptt_leader.py --send, and say e.g.
    "Retrieve the red box and bring it back to the starting zone."
    "Avoid the northeast quarter of the field."
    "Turn on."                       (start: the hub needs a target and a start)
    "Change of plans, the black one is the target now."
    "Abort the mission."
"""
import argparse
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from command_center.adapters.remote_voice_adapter import (I2CSource, MQTTSource,  # noqa: E402
                                                          RemoteVoiceAdapter)
from command_center.fakes import FakeCamera, FakeClaw, FakeFlight, FakePayload  # noqa: E402
from command_center.hub import Hub, Modules, run  # noqa: E402
from command_center.mission_config import (add_config_options, config_from_options,  # noqa: E402
                                           home_position, search_size, to_field_config)
from command_center.mission_setup import build_search  # noqa: E402
from command_center.types import CubeColor  # noqa: E402


def stamp(line):
    print(time.strftime("%H:%M:%S ") + str(line), flush=True)


def main():
    ap = argparse.ArgumentParser()
    add_config_options(ap)
    ap.add_argument("--source", choices=["i2c", "mqtt"], default="i2c")
    ap.add_argument("--broker", default="172.20.10.5", help="Pi's MQTT broker (--source mqtt)")
    ap.add_argument("--bus", type=int, default=1, help="I2C bus (Jetson header pins 3/5 = bus 1)")
    ap.add_argument("--speed", type=float, default=1.0, help="simulated flight speed, m/s")
    ap.add_argument("--listen-only", action="store_true",
                    help="no hub and no flight code at all: print what arrives and what the hub would get")
    args = ap.parse_args()

    config = config_from_options(args)
    source = I2CSource(bus=args.bus, log=stamp) if args.source == "i2c" else MQTTSource(args.broker, log=stamp)
    voice = RemoteVoiceAdapter(source, field=to_field_config(config), log=stamp)

    if args.listen_only:
        stamp(f"LISTEN ONLY on {args.source} (no hub, nothing can move). Ctrl+C to stop.")
        try:
            while True:
                for command in voice.get_commands(time.monotonic()):
                    stamp(f"  hub would get: {command}")
                time.sleep(0.1)
        except KeyboardInterrupt:
            stamp(f"stopped; {len(voice.received)} command(s) received")
        return

    width, length = search_size(config)
    cubes = [(CubeColor.RED, 0.22 * width, 0.79 * length), (CubeColor.BLACK, 0.77 * width, 0.23 * length),
             (CubeColor.YELLOW, 0.79 * width, 0.79 * length), (CubeColor.BLUE, 0.44 * width, 0.50 * length)]
    flight = FakeFlight(speed=args.speed)
    hub = Hub(Modules(
        search=build_search(config),
        pose_source=flight,
        camera=FakeCamera(flight, cubes, home=home_position(config)),
        voice=voice,
        flight=flight,
        claw=FakeClaw(),
        payload=FakePayload(message="CUBE ID 7"),
    ), config, log=lambda line: stamp("hub: " + str(line)))

    stamp(f"listening on {args.source}; field {width:.1f} x {length:.1f} m, start corner {config.start_corner}")
    stamp("waiting for a target and a start command from the leader...")
    try:
        run(hub)
    except KeyboardInterrupt:
        pass
    stamp(f"final state: {hub.state.name}")


if __name__ == "__main__":
    main()
