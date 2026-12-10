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
MAX_TOKENS = 160   # a looping small model otherwise runs ~35 s on the Pi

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
            "maxItems": 4,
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
Bringing the die back to the start is always part of the mission: it is not a command.
"quarter" means NE/NW/SE/SW; only use a _corner region when the leader says "corner".
If the leader corrects themselves ("no wait", "instead"), output only the final choice.
"""

FEW_SHOT = [
    ("Go get the red die.", [{"cmd": "retrieve", "color": "red", "region": None}]),
    ("Change of plans, the black one is the target now, it should be in the northwest corner.",
     [{"cmd": "retrieve", "color": "black", "region": "NW_corner"}]),
    ("Heads up, the yellow die is sitting in the southeast quarter.",
     [{"cmd": "location_hint", "color": "yellow", "region": "SE"}]),
    ("Keep out of the eastern half and fetch the blue die.",
     [{"cmd": "avoid_region", "region": "E"}, {"cmd": "retrieve", "color": "blue", "region": None}]),
    ("Keep to the far north of the field until you reach the western half and then get the red die in the southwest corner.",
     [{"cmd": "route_constraint", "stay_in": "N", "until": "W"},
      {"cmd": "retrieve", "color": "red", "region": "SW_corner"}]),
    ("Hug the west side until you're in the northern half.",
     [{"cmd": "route_constraint", "stay_in": "W", "until": "N"}]),
    ("Grab the blue box and bring it back to the starting zone.",
     [{"cmd": "retrieve", "color": "blue", "region": None}]),
    ("Get the red one, no wait, the yellow one.", [{"cmd": "retrieve", "color": "yellow", "region": None}]),
    ("Stay out of the southwest quarter and the northeast corner.",
     [{"cmd": "avoid_region", "region": "SW"}, {"cmd": "avoid_region", "region": "NE_corner"}]),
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


# ---- conversion from the regex parser's (name, args) form ------------------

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
        "max_tokens": MAX_TOKENS,
        "response_format": {"type": "json_schema", "json_schema": {"name": "commands", "schema": COMMAND_SCHEMA}},
        # Qwen3-style models: skip the thinking block.
        "chat_template_kwargs": {"enable_thinking": False},
    }
    req = urllib.request.Request(f"{url}/v1/chat/completions", data=json.dumps(body).encode(),
                                 headers={"Content-Type": "application/json"})
    with urllib.request.urlopen(req, timeout=timeout) as resp:
        return json.load(resp)["choices"][0]["message"]["content"]


# ---- harness: clean the text, skip the LLM when easy, repair its answer ---------

# Whisper homophones, only where the context makes the meaning clear.
_ASR_FIXES = [
    (r"\bread\b(?=\s+(?:die|dice|cube|box|block|one|object)\b)", "red"),
    (r"\b(?:the|a)\s+read\b", lambda m: m.group(0)[:-4] + "red"),
    (r"\bblew\b(?=\s+(?:die|dice|cube|box|block|one|object)\b)", "blue"),
    (r"\bdye\b", "die"),
    # "claw" misheard (heard on the Pi: clock, cloud, cloth); only right after a claw verb
    (r"\b(open|close|closed|release|grab|drop|shut)\s+(the\s+|a\s+)?"
     r"(clock|clocks|cloud|clouds|cloth|clothes|clot|clog|clove|claws|clause|claus|clow|claude|flaw|club|crawl|call)\b",
     lambda m: m.group(1) + " " + (m.group(2) or "the ") + "claw"),
    (r"\b(north|south)\s+(east|west)\b", r"\1\2"),
]
_STEALTH_WORDS = ["undetected", "quiet", "quietly", "stealth", "unseen", "silent", "low"]
_AVOID_CUES = re.compile(r"\b(avoid\w*|stay(?:ing)? (?:out|away|clear)|keep(?:ing)? (?:out|away|clear)|"
                         r"steer clear|don t (?:go|enter|fly)|do not (?:go|enter|fly)|never (?:go|enter)|"
                         r"no fly)\b")
_ROUTE_CUES = re.compile(r"\b(until|till|before)\b")
# "arm" starts the mission: only if the leader said so ("Open the clock" was turned into arm).
_ARM_CUES = re.compile(r"\b(arm|turn on|turnon|power on|start|launch|take ?off|begin|go)\b")
# Anything that suggests more than one instruction, or a correction: ask the LLM.
_COMPLEX = re.compile(r"\b(and|then|until|till|while|but|instead|wait|no|not|don t|after|before|also|except)\b|,")
_REGIONISH = re.compile(r"north|south|east|west|corner|quarter|half|side|wall|center|centre|middle")


def clean_asr(text: str) -> str:
    for pattern, repl in _ASR_FIXES:
        text = re.sub(pattern, repl, text, flags=re.IGNORECASE)
    return text


def _easy(p: str, regex_cmds: list[dict]) -> bool:
    """True if the regex parser alone can be trusted with this sentence."""
    if len(regex_cmds) != 1 or _COMPLEX.search(p):
        return False
    cmd = regex_cmds[0]
    if cmd["cmd"] == "abort":
        return True
    colors = sum(bool(re.search(rf"\b{c}\b", p)) for c in COLORS)
    if cmd["cmd"] == "retrieve":
        if _AVOID_CUES.search(p) or _ROUTE_CUES.search(p):
            return False
        return colors == 1 and (cmd.get("region") is not None or not _REGIONISH.search(p))
    return cmd["cmd"] in ("avoid_region", "arm", "set_start_corner", "set_field_size", "claw") and colors == 0


def _fix_region(region: Optional[str], p: str) -> Optional[str]:
    """Match corner vs quarter to what was said, e.g. NE_corner -> NE if no 'corner'."""
    if not region:
        return region
    base, _, kind = region.partition("_")
    if kind == "corner" and "corner" not in p:
        return base
    if base in QUARTERS and not kind:
        words = r"\s*-?\s*".join(_DIR_WORDS[d] for d in base)
        if re.search(rf"{words}(?:ern)?\s+corner", p):
            return base + "_corner"
    return region


def repair(cmds: list[dict], p: str) -> tuple[Optional[list[dict]], list[str]]:
    """Fix or drop the small model's typical mistakes. None = reject (use regex)."""
    notes, out = [], []
    for c in cmds:
        c = dict(c)
        for key in ("region", "stay_in", "until"):
            if key in c:
                fixed = _fix_region(c[key], p)
                if fixed != c[key]:
                    notes.append(f"{key} {c[key]} -> {fixed}")
                    c[key] = fixed
        kind = c["cmd"]
        if kind == "abort":
            said = any(re.search(rf"\b{w}\b", p) for w in _STEALTH_WORDS)
            if c.get("stealth") != said:
                notes.append(f"stealth -> {said}")
                c["stealth"] = said
        if kind == "avoid_region" and not _AVOID_CUES.search(p):
            notes.append(f"dropped avoid {c['region']}: no avoid wording")
            continue
        if kind == "arm" and not _ARM_CUES.search(p):
            notes.append("dropped arm: no start wording")
            continue
        if kind == "route_constraint" and not _ROUTE_CUES.search(p):
            notes.append("dropped route_constraint: no 'until'")
            continue
        if kind == "set_start_corner" and any(re.search(rf"\b{col}\b", p) for col in COLORS):
            notes.append("dropped set_start_corner: sentence is about a die")
            continue
        problem = _grounded(c, p)
        if problem:
            if kind == "retrieve" and problem.startswith("region"):
                notes.append(f"retrieve region dropped: {problem}")
                c["region"] = None
            elif kind in ("retrieve", "abort", "set_field_size"):
                return None, notes + [f"ungrounded: {problem}"]
            else:
                notes.append(f"dropped {kind}: {problem}")
                continue
        if c not in out:
            out.append(c)
    avoided = {c["region"] for c in out if c["cmd"] == "avoid_region"}
    for c in out:
        if c["cmd"] == "retrieve" and c.get("region") in avoided:
            notes.append(f"retrieve region {c['region']} is also avoided: dropped it")
            c["region"] = None
    retrieves = [c for c in out if c["cmd"] == "retrieve"]
    if len(retrieves) > 1:
        notes.append("several targets: kept the last")
        out = [c for c in out if c["cmd"] != "retrieve" or c is retrieves[-1]]
    return out, notes


def interpret(text: str, url: str = DEFAULT_URL, timeout: float = TIMEOUT_S) -> Interpretation:
    original = text
    text = clean_asr(text)
    p = _normalize(text)
    regex_cmds = from_regex(parse(text))
    notes = [f"asr fix: {text!r}"] if text != original else []
    if _easy(p, regex_cmds):
        return Interpretation(original, regex_cmds, "regex", 0.0, notes=notes + ["simple sentence: llm skipped"])

    t0 = time.monotonic()
    try:
        raw = ask_llm(text, url, timeout)
    except (urllib.error.URLError, TimeoutError, OSError, KeyError, ValueError) as e:
        src = "regex" if regex_cmds else "none"
        return Interpretation(original, regex_cmds, src, time.monotonic() - t0, notes=notes + [f"llm unavailable: {e}"])
    latency = time.monotonic() - t0

    try:
        cmds = json.loads(raw)["commands"]
    except (ValueError, KeyError, TypeError) as e:
        return Interpretation(original, regex_cmds, "regex" if regex_cmds else "none", latency, raw,
                              notes + [f"bad llm json: {e}"])

    cmds, fixes = repair(cmds, p)
    notes += fixes
    if cmds is None:
        return Interpretation(original, regex_cmds, "regex" if regex_cmds else "none", latency, raw, notes)

    if not cmds and regex_cmds:
        return Interpretation(original, regex_cmds, "regex", latency, raw, notes + ["llm gave nothing usable"])
    regex_target = next((c for c in regex_cmds if c["cmd"] == "retrieve"), None)
    if regex_target and not any(c["cmd"] in ("retrieve", "location_hint", "abort") for c in cmds):
        cmds = cmds + [dict(regex_target, region=_fix_region(regex_target.get("region"), p))]
        notes.append("llm missed the target: added it from regex")
    if regex_target and regex_target.get("region") and not (_AVOID_CUES.search(p) or _ROUTE_CUES.search(p)):
        for c in cmds:
            if c["cmd"] == "retrieve" and c["color"] == regex_target["color"] and not c.get("region"):
                c["region"] = _fix_region(regex_target["region"], p)
                notes.append(f"retrieve region {c['region']} filled in from regex")

    # Safety: the abort keywords always win, even if the model missed them.
    if any(c["cmd"] == "abort" for c in regex_cmds) and not any(c["cmd"] == "abort" for c in cmds):
        return Interpretation(original, regex_cmds, "regex", latency, raw, notes + ["abort keyword overrides llm"])

    return Interpretation(original, cmds, "llm" if cmds else "none", latency, raw, notes)
