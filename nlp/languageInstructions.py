"""
Text front-end for Leader's Intent: a console for trying sentences.

Type a line and press Enter to see how it is read and what the mission would
do. Nothing is sent to the drone from here: on the drone, the hub gets these
commands through command_center/adapters/voice_adapter.py. With --llm, a local
llama.cpp server interprets the line (see llm_intent.py) and parse() below is
the fallback. No cloud: only localhost. Every leader command is logged
(Rules App. B).

    python3 -m nlp.languageInstructions                          # regex parser only
    python3 -m nlp.languageInstructions --start-corner NE --field 12.2x13.7   # meters
    python3 -m nlp.languageInstructions --llm                    # LLM at http://127.0.0.1:8081
"""

from __future__ import annotations

import argparse
import json
import re
import time
from dataclasses import dataclass
from typing import Optional

from nlp.commands import COMMANDS
from nlp.intent import CORNERS, FT, YD, FieldConfig, Intent

COLORS = ["blue", "red", "yellow", "black"]  # Rules §2.7; matches CubeColor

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

FIELD_SIZE = re.compile(r"\bfield\b.*?(\d+(?:\.\d+)?)\s*(?:by|x)\s*(\d+(?:\.\d+)?)\s*([a-z]*)")
# Spoken sizes default to feet; everything downstream is meters.
UNITS = {"m": 1.0, "meter": 1.0, "meters": 1.0, "metre": 1.0, "metres": 1.0,
         "yd": YD, "yard": YD, "yards": YD}
START_ZONE = re.compile(r"\bstart(?:ing)?\s*(?:zone|corner)?\b")


@dataclass
class Context:
    intent: Intent
    field: FieldConfig
    llm_url: Optional[str] = None   # None = regex parser only
    log_path: str = "leader_log.jsonl"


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
        k = UNITS.get(size.group(3), FT)
        return "set_field", {"width_m": float(size.group(1)) * k, "length_m": float(size.group(2)) * k}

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


def log_leader(ctx: Context, entry: dict) -> None:
    """Appendix B: communication between leader and vehicles."""
    with open(ctx.log_path, "a") as f:
        f.write(json.dumps({"t": time.time(), **entry}) + "\n")


def handle(line: str, ctx: Context) -> None:
    if ctx.llm_url:
        from nlp.llm_intent import interpret, to_handler

        it = interpret(line, ctx.llm_url)
        log_leader(ctx, {"text": line, "source": it.source, "commands": it.commands,
                         "latency_s": round(it.latency_s, 3), "notes": it.notes})
        for n in it.notes:
            print(f"[llm] {n}")
        actions = [to_handler(c) for c in it.commands]
    else:
        result = parse(line)
        log_leader(ctx, {"text": line, "source": "regex", "commands": [result] if result else []})
        actions = [result] if result else []

    if not actions:
        print("[?] Not understood. Current mission unchanged.")
        return
    for name, args in actions:
        print(f"[intent] {name} {args}")
        COMMANDS[name](args, ctx)


def repl(ctx: Context) -> None:
    f = ctx.field
    print(f"Leader's Intent. Field {f.width_m:.2f}x{f.length_m:.2f} m, "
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
    parser.add_argument("--field", type=_field_size, default=(13.716, 13.716),
                        help="Field size in meters, WIDTHxLENGTH (west-east x south-north).")
    parser.add_argument("--start-corner", choices=CORNERS, default="SW",
                        help="Corner the judges put the start zone in.")
    parser.add_argument("--llm", nargs="?", const="http://127.0.0.1:8081", default=None,
                        metavar="URL", help="Interpret with a local llama-server.")
    args = parser.parse_args()

    field = FieldConfig(width_m=args.field[0], length_m=args.field[1],
                        start_corner=args.start_corner)
    repl(Context(intent=Intent(), field=field, llm_url=args.llm))


if __name__ == "__main__":
    main()
