"""
Regex parser for Leader's Intent, plus a console for trying sentences.

parse() is the fallback behind the LLM (llm_intent.py). The console sends each
typed line through the same voice adapter the hub uses and prints the hub
commands it would receive. Nothing reaches the drone from here.

    python3 -m nlp.languageInstructions                          # regex parser only
    python3 -m nlp.languageInstructions --start-corner NE --field 12.2x13.7   # meters
    python3 -m nlp.languageInstructions --llm                    # LLM at http://127.0.0.1:8081
"""

from __future__ import annotations

import argparse
import re
from typing import Optional

from nlp.intent import CORNERS, FT, YD, FieldConfig

COLORS = ["blue", "red", "yellow", "black"]  # Rules §2.7; matches CubeColor

ABORT_WORDS = ["abort", "kill", "stop", "emergency"]
# "die" is also the target object, so it only aborts as the whole command.
ABORT_PHRASES = {"die", "die now"}
ARM_PHRASES = {"turn on", "turnon", "on", "arm"}
HINT_WORDS = ["moved", "reported", "located", "spotted", "now in", "is in"]
# Direct claw control (demo): "open the claw", "close the gripper", "grab", "release".
CLAW_OPEN = re.compile(r"\b(open|release|let go|drop)\b")
CLAW_CLOSE = re.compile(r"\b(close|grab|grip|clamp|squeeze)\b")
CLAW_WORDS = re.compile(r"\b(claw|gripper|grabber|hand|pincer)s?\b")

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

    # Whole-command phrases ("turn on", "die") ignore end punctuation ("Turn on.").
    phrase = p.strip(" .")

    # Abort is always checked first.
    if phrase in ABORT_PHRASES or _has_any(p, ABORT_WORDS):
        return "abort", {"stealth": "undetected" in p}

    if phrase in ARM_PHRASES:
        return "arm", {}

    # Claw: needs the word "claw" (or similar), or the verb alone ("grab", "open").
    words = p.split()
    if CLAW_WORDS.search(p) or len(words) <= 2:
        opening, closing = CLAW_OPEN.search(p), CLAW_CLOSE.search(p)
        if opening and not closing:
            return "claw", {"action": "open"}
        if closing and not opening:
            return "claw", {"action": "close"}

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


def regex_only(text: str):
    """Interpret with parse() alone, in the same form as llm_intent.interpret()."""
    from nlp.llm_intent import Interpretation, from_regex

    commands = from_regex(parse(text))
    return Interpretation(text, commands, "regex" if commands else "none")


def _field_size(value: str) -> tuple[float, float]:
    w, _, l = value.lower().partition("x")
    return float(w), float(l)


def main() -> None:
    from command_center.adapters.voice_adapter import VoiceAdapter

    parser = argparse.ArgumentParser(description="Try Leader's Intent sentences.")
    parser.add_argument("--field", type=_field_size, default=(13.716, 13.716),
                        help="Field size in meters, WIDTHxLENGTH (west-east x south-north).")
    parser.add_argument("--start-corner", choices=CORNERS, default="SW",
                        help="Corner the judges put the start zone in.")
    parser.add_argument("--llm", nargs="?", const="http://127.0.0.1:8081", default=None,
                        metavar="URL", help="Interpret with a local llama-server.")
    args = parser.parse_args()

    field = FieldConfig(width_m=args.field[0], length_m=args.field[1],
                        start_corner=args.start_corner)
    voice = VoiceAdapter(field=field, interpreter=None if args.llm else regex_only,
                         llm_url=args.llm, background=False)
    print(f"Leader's Intent. Field {field.width_m:.2f}x{field.length_m:.2f} m, "
          f"start corner {field.start_corner}. Type 'quit' to exit.")
    while True:
        try:
            line = input("> ")
        except (EOFError, KeyboardInterrupt):
            print()
            break
        if line.strip().lower() in {"quit", "exit", "q"}:
            break
        voice.hear(line)
        voice.understand_waiting()
        for command in voice.get_commands(0.0):
            print("[hub]", command)


if __name__ == "__main__":
    main()
