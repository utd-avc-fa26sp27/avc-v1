"""
LLM front-end for Leader's Intent (Rules §3.3.3 requires an LLM).

A local model served by llama.cpp (`llama-server`, runs on the Mac, the ground
computer or the Jetson) turns the leader's sentence into a list of commands.
The server is forced to answer in COMMAND_SCHEMA, so the output always parses.

Every color and compass direction the model returns must appear in the words
the leader actually said ("grounding"). If the model is down, slow, or returns
something ungrounded, we fall back to the regex parser in languageInstructions.

The command format is provisional until it is agreed with Search (James) and
the hub. No network beyond localhost: all processing stays at the edge.
"""

from __future__ import annotations

import json
import re
import time
import urllib.error
import urllib.request
from dataclasses import dataclass, field
from typing import Optional

from nlp.intent import FT, YD
from nlp.languageInstructions import COLORS, _normalize, parse

DEFAULT_URL = "http://127.0.0.1:8081"
TIMEOUT_S = 10.0

DIRECTIONS = ["N", "S", "E", "W"]
QUARTERS = ["NE", "NW", "SE", "SW"]
REGIONS = DIRECTIONS + QUARTERS + [f"{q}_corner" for q in QUARTERS]
UNITS = {"ft": FT, "yd": YD, "m": 1.0}

_color = {"type": "string", "enum": COLORS}
_region = {"type": "string", "enum": REGIONS}


def _cmd(name: str, props: dict, required: list[str]) -> dict:
    return {
        "type": "object",
        "properties": {"cmd": {"const": name}, **props},
        "required": ["cmd", *required],
        "additionalProperties": False,
    }


COMMAND_SCHEMA = {
    "type": "object",
    "properties": {
        "commands": {
            "type": "array",
            "items": {"anyOf": [
                _cmd("retrieve", {"color": _color, "region": {"anyOf": [_region, {"type": "null"}]}},
                     ["color", "region"]),
                _cmd("location_hint", {"color": _color, "region": _region}, ["color", "region"]),
                _cmd("avoid_region", {"region": _region}, ["region"]),
                _cmd("route_constraint", {"stay_in": _region, "until": _region}, ["stay_in", "until"]),
                _cmd("abort", {"stealth": {"type": "boolean"}}, ["stealth"]),
                _cmd("arm", {}, []),
                _cmd("set_start_corner", {"corner": {"type": "string", "enum": QUARTERS}}, ["corner"]),
                _cmd("set_field_size", {"width": {"type": "number"}, "length": {"type": "number"},
                                        "unit": {"type": "string", "enum": list(UNITS)}},
                     ["width", "length", "unit"]),
            ]},
        },
    },
    "required": ["commands"],
    "additionalProperties": False,
}

SYSTEM_PROMPT = """\
You turn a mission leader's instruction to an autonomous drone into JSON commands.

The drone searches an indoor field for foam dice and brings the target die back to
the starting zone. Dice colors: blue, red, yellow, black. Obstacles are avoided
automatically; do not emit commands for them.

Commands:
- retrieve(color, region): make this die the target. region is where to look first if
  the leader says so, else null. Use for new targets and target changes.
- location_hint(color, region): a report that a die is in / moved to a region, with no
  instruction to go get it.
- avoid_region(region): never enter this region.
- route_constraint(stay_in, until): stay inside region stay_in until reaching region until.
- abort(stealth): end the mission now. stealth=true if told to stay undetected/quiet.
- arm: power on / arm the drone.
- set_start_corner(corner): the starting zone is in this corner.
- set_field_size(width, length, unit): field is width (west-east) by length (south-north).

Regions: N, S, E, W are halves ("north half", "far south", "eastern half").
NE, NW, SE, SW are quarters ("northeast quarter", "southwest part").
NE_corner, NW_corner, SE_corner, SW_corner are corners.

Rules: output only what the leader asked for. Several instructions in one sentence
become several commands, in the order given. If the instruction is not about the
mission, output {"commands": []}. Never invent a color or region the leader did not say.
"""

FEW_SHOT = [
    ("Go get the red die.", [{"cmd": "retrieve", "color": "red", "region": None}]),
    ("Change of plans, the black one is the target now, it should be in the northwest corner.",
     [{"cmd": "retrieve", "color": "black", "region": "NW_corner"}]),
    ("Heads up, the yellow die is sitting in the southeast quarter.",
     [{"cmd": "location_hint", "color": "yellow", "region": "SE"}]),
    ("Keep out of the eastern half and fetch the blue die.",
     [{"cmd": "avoid_region", "region": "E"}, {"cmd": "retrieve", "color": "blue", "region": None}]),
    ("Hug the west side until you're in the northern half.",
     [{"cmd": "route_constraint", "stay_in": "W", "until": "N"}]),
    ("Land immediately.", [{"cmd": "abort", "stealth": False}]),
    ("What's the weather like?", []),
]


@dataclass
class Interpretation:
    text: str
    commands: list[dict]
    source: str                 # "llm" | "regex" | "none"
    latency_s: float = 0.0
    llm_raw: Optional[str] = None
    notes: list[str] = field(default_factory=list)


# ---- grounding ---------------------------------------------------------------

_DIR_WORDS = {"N": "north", "S": "south", "E": "east", "W": "west"}


def _said_direction(d: str, p: str) -> bool:
    return _DIR_WORDS[d] in p or re.search(rf"\b{d.lower()}\b", p) is not None


def _grounded(cmd: dict, p: str) -> Optional[str]:
    """None if every color/region in cmd was said; else the reason it wasn't."""
    color = cmd.get("color")
    if color and not re.search(rf"\b{color}\b", p):
        return f"color {color!r} not said"
    for key in ("region", "stay_in", "until", "corner"):
        region = cmd.get(key)
        if not region:
            continue
        base, _, kind = region.partition("_")
        for d in base:
            if not _said_direction(d, p):
                return f"{key} {region!r}: {_DIR_WORDS[d]} not said"
        if kind == "corner" and "corner" not in p:
            return f"{key} {region!r}: corner not said"
    if cmd["cmd"] == "set_field_size":
        nums = {float(n) for n in re.findall(r"\d+(?:\.\d+)?", p)}
        if cmd["width"] not in nums or cmd["length"] not in nums:
            return "field size numbers not said"
    return None


# ---- conversion to/from the regex parser's (name, args) form ------------------

def from_regex(result: Optional[tuple[str, dict]]) -> list[dict]:
    if result is None:
        return []
    name, args = result
    if name == "set_field" and "start_corner" in args:
        return [{"cmd": "set_start_corner", "corner": args["start_corner"]}]
    if name == "set_field":
        return [{"cmd": "set_field_size", "width": args["width_m"], "length": args["length_m"], "unit": "m"}]
    cmd = {"cmd": name, **args}
    for key in ("region",):
        if cmd.get(key):
            cmd[key] = cmd[key].removesuffix("_half")
    return [cmd]


def to_handler(cmd: dict) -> tuple[str, dict]:
    """(name, args) for commands.COMMANDS."""
    name = cmd["cmd"]
    args = {k: v for k, v in cmd.items() if k != "cmd"}
    if name == "set_start_corner":
        return "set_field", {"start_corner": args["corner"]}
    if name == "set_field_size":
        k = UNITS[args["unit"]]
        return "set_field", {"width_m": args["width"] * k, "length_m": args["length"] * k}
    return name, args


# ---- LLM call ------------------------------------------------------------------

def _messages(text: str) -> list[dict]:
    msgs = [{"role": "system", "content": SYSTEM_PROMPT}]
    for q, cmds in FEW_SHOT:
        msgs.append({"role": "user", "content": q})
        msgs.append({"role": "assistant", "content": json.dumps({"commands": cmds})})
    msgs.append({"role": "user", "content": text})
    return msgs


def ask_llm(text: str, url: str = DEFAULT_URL, timeout: float = TIMEOUT_S) -> str:
    body = {
        "messages": _messages(text),
        "temperature": 0,
        "max_tokens": 256,
        "response_format": {"type": "json_schema", "json_schema": {"name": "commands", "schema": COMMAND_SCHEMA}},
        # Qwen3-style models: skip the thinking block.
        "chat_template_kwargs": {"enable_thinking": False},
    }
    req = urllib.request.Request(f"{url}/v1/chat/completions", data=json.dumps(body).encode(),
                                 headers={"Content-Type": "application/json"})
    with urllib.request.urlopen(req, timeout=timeout) as resp:
        return json.load(resp)["choices"][0]["message"]["content"]


def interpret(text: str, url: str = DEFAULT_URL, timeout: float = TIMEOUT_S) -> Interpretation:
    p = _normalize(text)
    regex_cmds = from_regex(parse(text))
    t0 = time.monotonic()
    try:
        raw = ask_llm(text, url, timeout)
    except (urllib.error.URLError, TimeoutError, OSError, KeyError, ValueError) as e:
        src = "regex" if regex_cmds else "none"
        return Interpretation(text, regex_cmds, src, time.monotonic() - t0, notes=[f"llm unavailable: {e}"])
    latency = time.monotonic() - t0

    try:
        cmds = json.loads(raw)["commands"]
    except (ValueError, KeyError, TypeError) as e:
        return Interpretation(text, regex_cmds, "regex" if regex_cmds else "none", latency, raw,
                              [f"bad llm json: {e}"])

    problems = [r for r in (_grounded(c, p) for c in cmds) if r]
    if problems:
        return Interpretation(text, regex_cmds, "regex" if regex_cmds else "none", latency, raw,
                              [f"ungrounded: {r}" for r in problems])

    # Safety: the abort keywords always win, even if the model missed them.
    if any(c["cmd"] == "abort" for c in regex_cmds) and not any(c["cmd"] == "abort" for c in cmds):
        return Interpretation(text, regex_cmds, "regex", latency, raw, ["abort keyword overrides llm"])

    return Interpretation(text, cmds, "llm" if cmds else "none", latency, raw)
