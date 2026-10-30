# Leader's Intent (NLP)

Turns what the mission leader says ("Retrieve the blue box", "Avoid the southwest quarter of the field", "Abort the mission") into commands the hub acts on.

**Analogy:** an interpreter in the control tower. The leader speaks plain English; the interpreter writes it down as a short, exact order the crew can follow, and refuses to guess at words that weren't said.

## How a sentence becomes a command

```
leader's words ──► voice adapter ──► local LLM ──► grounding check ──► hub command
                   (queues it,         (llama.cpp,     (every color and      {"kind": "target", ...}
                    never waits)        no cloud)       direction must
                                                         have been said)
                                            │                  │ fails / LLM down
                                            └──────────────────┴──► regex parser (fallback)
```

- **Rules §3.3.3** requires an LLM; **§2.2** requires processing at the edge. The model runs locally through `llama-server`; nothing leaves the machine.
- **Grounding:** if the LLM names a color or direction the leader didn't say, its answer is thrown out and the regex parser's reading is used instead.
- **Abort always wins:** if the regex parser hears an abort word the LLM missed, the abort goes through.
- Every sentence is logged with how it was read (LLM or regex) and how long it took (Appendix B).

## What it understands

| Command | Example | Sent to the hub as |
|---|---|---|
| retrieve | "Retrieve the blue box and bring it back to the starting zone." | `target` |
| arm | "turn on" | `start` |
| abort | "Abort the mission, remain undetected." | `abort` |
| avoid_region | "Avoid the southwest quarter of the field." | `avoid`, with every zone said so far |
| set_start_corner | "The starting zone is in the northeast corner." | moves the avoid zones |
| set_field_size | "The field is 40 by 45 feet." | moves the avoid zones |
| location_hint | "The blue object has moved to the northeast quarter." | logged only (no hub command yet) |
| route_constraint | "Stay to the far south until you reach the eastern half." | logged only (no hub command yet) |

Colors: blue, red, yellow, black (Rules §2.7). Regions: halves (N/S/E/W), quarters (NE/NW/SE/SW) and corners (about 10 ft square), turned into field coordinates for whichever corner the judges pick as the start (`field_geometry.py`).

## Files

| File | What it is |
|---|---|
| `llm_intent.py` | The LLM step: prompt, output schema, grounding check, fallback |
| `languageInstructions.py` | Regex parser, plus a console for trying sentences |
| `field_geometry.py` | Compass regions → field-frame rectangles (Search contract Q5) |
| `intent.py` | Field settings and the mission's current intent |
| `commands/` | What each command does in the console |
| `eval_llm.py` | Scores the LLM on the judges' sentences and paraphrases |
| `../command_center/adapters/voice_adapter.py` | Plugs all of this into the hub's voice slot |
| `../tests/test_parse.py`, `../tests/test_voice_adapter.py` | Tests (no LLM needed) |

## Running it

From the repo root. Start a local model first (install llama.cpp: `brew install llama.cpp`):

```bash
llama-server -hf ggml-org/gemma-3-4b-it-GGUF:Q4_K_M --no-mmproj --port 8081   # or Qwen/Qwen2.5-3B-Instruct-GGUF:Q4_K_M
```

```bash
python -m nlp.languageInstructions --llm                 # type sentences, see how they're read
python -m nlp.languageInstructions --start-corner NE     # regex parser only, start zone in the NE corner
python -m nlp.eval_llm -v                                # score the model on the test sentences
python -m pytest tests/test_parse.py tests/test_voice_adapter.py -v
```

Without a running model, everything falls back to the regex parser.

## Tested so far

- Both models above, on a MacBook, through the real hub (pretend flight, camera, claw and NFC): a target change mid-search and an abort mid-flight both worked. Interpretation took 0.2 to 0.6 s for short commands and up to about 2 s for long sentences.
- Both models sometimes add regions nobody said on long sentences; the grounding check caught every case.

## Still to decide

- Where the LLM runs: the Jetson (shared memory with the camera and CV), the ground computer (needs the mentor to confirm it counts as "edge"), or the BrainChip (likely only wake-word or keyword spotting).
- Speech-to-text from the leader's microphone (it calls `VoiceAdapter.hear()`).
- Hub commands for "search a region first", location hints, route constraints and stealth.
- Target change after the drone already holds a cube (Challenge 3): the hub's state machine doesn't handle it yet.
