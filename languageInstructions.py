"""
Text front-end for Leader's Intent.

Type a line and press Enter. Later, speech-to-text will feed the same parse().
No GPS, no network, no LLM. Only MAVLink to the Cube Orange and the ESP32 radio.

    python3 languageInstructions.py                          # dry-run, no hardware
    python3 languageInstructions.py --start-corner NE --field 40x45
    python3 languageInstructions.py --execute                # real Cube Orange (props off)
    python3 languageInstructions.py --execute --bridge       # also open the ESP32 radio
"""

from __future__ import annotations

import argparse
import re
from dataclasses import dataclass
from typing import Optional

from commands import COMMANDS
from intent import CORNERS, FieldConfig, Intent

FC_PORT = "/dev/ttyACM0"
FC_BAUD = 57600
ESP32_PORT = "/dev/ttyUSB0"

COLORS = ["blue", "red", "yellow", "black", "green", "orange"]

ABORT_WORDS = ["abort", "kill", "stop", "emergency"]
# "die" is also the target object, so it only aborts as the whole command.
ABORT_PHRASES = {"die", "die now"}
ARM_PHRASES = {"turn on", "turnon", "on", "arm"}
HINT_WORDS = ["moved", "reported", "located", "spotted", "now in", "is in"]

# Compound directions must come before single ones.
REGION_PATTERNS = [
    (r"north\s*-?\s*east", "NE"),
    (r"north\s*-?\s*west", "NW"),
    (r"south\s*-?\s*east", "SE"),
    (r"south\s*-?\s*west", "SW"),
    (r"\bnorth(ern)?\b", "N"),
    (r"\bsouth(ern)?\b", "S"),
    (r"\beast(ern)?\b", "E"),
    (r"\bwest(ern)?\b", "W"),
]

FIELD_SIZE = re.compile(r"\bfield\b.*?(\d+(?:\.\d+)?)\s*(?:by|x)\s*(\d+(?:\.\d+)?)")
START_ZONE = re.compile(r"\bstart(?:ing)?\s*(?:zone|corner)?\b")


@dataclass
class Context:
    master: object          # pymavlink connection, or None in dry-run
    bridge: object          # v2v_bridge.V2VBridge, or None in dry-run
    intent: Intent
    field: FieldConfig


def _normalize(text: str) -> str:
    return " ".join(re.sub(r"[^a-z0-9.\s-]", " ", text.lower()).split())


def _has_any(phrase: str, words) -> bool:
    return any(re.search(rf"\b{w}\b", phrase) for w in words)


def _find_color(phrase: str) -> Optional[str]:
    for c in COLORS:
        if re.search(rf"\b{c}\b", phrase):
            return c
    return None


def _find_region(phrase: str) -> Optional[str]:
    for pattern, code in REGION_PATTERNS:
        if re.search(pattern, phrase):
            if "corner" in phrase:
                return f"{code}_corner"
            if "half" in phrase:
                return f"{code}_half"
            return code
    return None


def parse(text: str) -> Optional[tuple[str, dict]]:
    """Return (command_name, args) or None if not recognized."""
    p = _normalize(text)
    if not p:
        return None

    # Abort is always checked first.
    if p in ABORT_PHRASES or _has_any(p, ABORT_WORDS):
        return "abort", {"stealth": "undetected" in p}

    if p in ARM_PHRASES:
        return "arm", {}

    size = FIELD_SIZE.search(p)
    if size:
        return "set_field", {"width_ft": float(size.group(1)), "length_ft": float(size.group(2))}

    color = _find_color(p)
    region = _find_region(p)

    if not color and START_ZONE.search(p) and region:
        corner = region.split("_")[0]
        if corner in CORNERS:
            return "set_field", {"start_corner": corner}

    if color and region and _has_any(p, HINT_WORDS):
        return "location_hint", {"color": color, "region": region}

    if color:
        return "retrieve", {"color": color, "region": region}

    if region and re.search(r"\bavoid\b", p):
        return "avoid_region", {"region": region}

    return None


def connect_fc(port: str, baud: int):
    from pymavlink import mavutil

    print(f"[FC] Connecting {port} @ {baud} ...")
    master = mavutil.mavlink_connection(port, baud=baud)
    master.wait_heartbeat()
    print("[FC] Heartbeat OK.")
    return master


def connect_bridge(port: str):
    import v2v_bridge

    bridge = v2v_bridge.V2VBridge(port, name="Mission Brain")
    bridge.connect()
    bridge.send_message("NEW MISSION STARTING")
    return bridge


def handle(line: str, ctx: Context) -> None:
    result = parse(line)
    if result is None:
        print("[?] Not understood. Current mission unchanged.")
        return
    name, args = result
    print(f"[intent] {name} {args}")
    COMMANDS[name](args, ctx)


def repl(ctx: Context) -> None:
    mode = "LIVE" if ctx.master is not None else "DRY-RUN"
    f = ctx.field
    print(f"Leader's Intent ({mode}). Field {f.width_ft:g}x{f.length_ft:g} ft, "
          f"start corner {f.start_corner}. Type 'quit' to exit.")
    while True:
        try:
            line = input("> ")
        except (EOFError, KeyboardInterrupt):
            print()
            break
        if line.strip().lower() in {"quit", "exit", "q"}:
            break
        handle(line, ctx)


def _field_size(value: str) -> tuple[float, float]:
    w, _, l = value.lower().partition("x")
    return float(w), float(l)


def main() -> None:
    parser = argparse.ArgumentParser(description="Leader's Intent text commands.")
    parser.add_argument("--execute", action="store_true", help="Talk to the Cube Orange.")
    parser.add_argument("--bridge", action="store_true", help="Also open the ESP32 radio.")
    parser.add_argument("--port", default=FC_PORT)
    parser.add_argument("--baud", type=int, default=FC_BAUD)
    parser.add_argument("--esp-port", default=ESP32_PORT)
    parser.add_argument("--field", type=_field_size, default=(45.0, 45.0),
                        help="Field size in feet, WIDTHxLENGTH (west-east x south-north).")
    parser.add_argument("--start-corner", choices=CORNERS, default="SW",
                        help="Corner the judges put the start zone in.")
    args = parser.parse_args()

    field = FieldConfig(width_ft=args.field[0], length_ft=args.field[1],
                        start_corner=args.start_corner)
    master = connect_fc(args.port, args.baud) if args.execute else None
    bridge = connect_bridge(args.esp_port) if args.bridge else None
    ctx = Context(master=master, bridge=bridge, intent=Intent(), field=field)
    try:
        repl(ctx)
    finally:
        if bridge is not None:
            bridge.stop()
        if master is not None:
            master.close()


if __name__ == "__main__":
    main()
