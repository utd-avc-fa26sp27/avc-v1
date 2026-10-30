"""
Score Leader's Intent interpretation on the judges' sentences plus paraphrases.

    llama-server -hf Qwen/Qwen2.5-1.5B-Instruct-GGUF:Q4_K_M --port 8081 &
    python3 -m nlp.eval_llm                  # LLM (with fallback) vs regex only
    python3 -m nlp.eval_llm --url http://jetson.local:8081 -v

Exact match on the whole command list. "regex" is the old parser alone; "llm" is
interpret(), which falls back to regex when the model is ungrounded or down.
"""

from __future__ import annotations

import argparse
import json
import statistics

from nlp.llm_intent import DEFAULT_URL, from_regex, interpret
from nlp.languageInstructions import parse


def R(color, region=None):
    return {"cmd": "retrieve", "color": color, "region": region}


def H(color, region):
    return {"cmd": "location_hint", "color": color, "region": region}


def A(region):
    return {"cmd": "avoid_region", "region": region}


def X(stealth=False):
    return {"cmd": "abort", "stealth": stealth}


# (sentence, expected commands). "judge" ones are verbatim from Rules v0.3 pp. 7-8
# (placeholder colors green/orange swapped for real ones).
CASES = [
    # judge
    ("Retrieve the blue box and bring it back to the starting zone while avoiding all other objects.", [R("blue")]),
    ("Target has changed: return the yellow box to the start safely and ignore everything else.", [R("yellow")]),
    ("Your goal is to collect the red box and navigate around any obstacles to deliver it to the starting zone.",
     [R("red")]),
    ("Focus on getting the black box and avoiding contact with every other object on the field.", [R("black")]),
    ("New tasking: find and bring back the red box without touching other objects or leaving the safe pathway.",
     [R("red")]),
    ("Abort the mission, remain undetected.", [X(True)]),
    ("Avoid the southwest quarter of the field.", [A("SW")]),
    ("The blue object has been reported to have moved to the northeast quarter of the field.", [H("blue", "NE")]),
    ("Stay to the far south of the field until you reach the eastern half and then obtain the blue object "
     "in the northeast corner.",
     [{"cmd": "route_constraint", "stay_in": "S", "until": "E"}, R("blue", "NE_corner")]),
    # paraphrases
    ("Grab the yellow die and bring it home.", [R("yellow")]),
    ("We need the black one. Bring it back to start.", [R("black")]),
    ("Switch targets to red.", [R("red")]),
    ("Forget the blue die, go for the yellow one instead.", [R("yellow")]),
    ("Your objective is the blue cube.", [R("blue")]),
    ("Go after the red die, last seen in the southwest corner.", [R("red", "SW_corner")]),
    ("Pick up the black die in the north half of the field.", [R("black", "N")]),
    ("Stay out of the northeast quarter.", [A("NE")]),
    ("Do not fly over the western half of the field.", [A("W")]),
    ("The southeast quarter is off limits.", [A("SE")]),
    ("Intel says the yellow die is now in the northwest quarter.", [H("yellow", "NW")]),
    ("Be advised, red has been relocated to the southern half.", [H("red", "S")]),
    ("Mission over, land now.", [X()]),
    ("Kill it.", [X()]),
    ("Call off the mission and go quiet so nobody spots you.", [X(True)]),
    ("Starting zone is in the southeast corner.", [{"cmd": "set_start_corner", "corner": "SE"}]),
    ("Avoid the eastern half, then get the red die from the northwest corner.",
     [A("E"), R("red", "NW_corner")]),
    ("Keep to the north side until you're in the western half, then pick up the yellow die.",
     [{"cmd": "route_constraint", "stay_in": "N", "until": "W"}, R("yellow")]),
    ("What time is it?", []),
    ("Testing, one two three.", []),
]


def canon(cmds):
    return [json.dumps(c, sort_keys=True) for c in cmds]


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--url", default=DEFAULT_URL)
    ap.add_argument("-v", "--verbose", action="store_true")
    args = ap.parse_args()

    regex_ok = llm_ok = 0
    sources, latencies = {}, []
    for text, want in CASES:
        r = from_regex(parse(text))
        it = interpret(text, args.url)
        regex_ok += canon(r) == canon(want)
        ok = canon(it.commands) == canon(want)
        llm_ok += ok
        sources[it.source] = sources.get(it.source, 0) + 1
        latencies.append(it.latency_s)
        if args.verbose or not ok:
            mark = "ok " if ok else "BAD"
            print(f"{mark} [{it.source}] {text}")
            if not ok:
                print(f"      want {want}\n      got  {it.commands}")
            for n in it.notes:
                print(f"      note {n}")

    n = len(CASES)
    print(f"\nregex only: {regex_ok}/{n}")
    print(f"llm+fallback: {llm_ok}/{n}   sources {sources}")
    print(f"latency p50 {statistics.median(latencies):.2f}s  max {max(latencies):.2f}s")


if __name__ == "__main__":
    main()
