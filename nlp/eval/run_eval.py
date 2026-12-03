"""Score the LLM (alone and with the full harness) on nlp/eval/cases.py.

    python3 -m nlp.eval.run_eval --url http://127.0.0.1:8081 --label qwen2.5-1.5b

"model" = the LLM's own JSON, no checks. "harness" = interpret(): grounding,
regex fallback, abort override. Prints failures and a summary line.
"""
import argparse
import json
import time

from nlp import llm_intent
from nlp.eval.cases import CASES


def canon(cmds):
    out = []
    for c in cmds:
        c = dict(c)
        if c.get("cmd") == "set_field_size":   # compare sizes in meters
            k = llm_intent.UNITS[c.pop("unit")]
            c["width"], c["length"] = round(c["width"] * k, 2), round(c["length"] * k, 2)
        out.append(json.dumps(c, sort_keys=True))
    return sorted(out)


def correct(got, answers):
    return any(canon(got) == canon(a) for a in answers)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--url", default=llm_intent.DEFAULT_URL)
    ap.add_argument("--label", default="")
    ap.add_argument("--timeout", type=float, default=60.0)
    ap.add_argument("--only", default="", help="run only cases whose tags contain this")
    args = ap.parse_args()

    cases = [c for c in CASES if args.only in c[2]]
    model_ok = harness_ok = 0
    times = []
    for text, answers, tags in cases:
        t = time.monotonic()
        try:
            raw = llm_intent.ask_llm(text, args.url, args.timeout)
            model_cmds = json.loads(raw)["commands"]
        except Exception as e:  # noqa: BLE001
            raw, model_cmds = f"ERROR {e}", None
        times.append(time.monotonic() - t)
        m = model_cmds is not None and correct(model_cmds, answers)
        # Harness on the same sentence (second LLM call; cached prompt makes it cheap).
        res = llm_intent.interpret(text, args.url, args.timeout)
        h = correct(res.commands, answers)
        model_ok += m
        harness_ok += h
        if not (m and h):
            print(f"[{'ok ' if m else 'BAD'} model | {'ok ' if h else 'BAD'} harness/{res.source}] ({tags}) {text}")
            print(f"    model:   {raw}")
            print(f"    harness: {res.commands}  {res.notes}")
            print(f"    want:    {answers[0]}")
    n = len(cases)
    times.sort()
    print(f"\n{args.label}: model {model_ok}/{n}, harness {harness_ok}/{n}, "
          f"LLM time median {times[n // 2]:.1f}s, max {times[-1]:.1f}s")


if __name__ == "__main__":
    main()
