# Adapters

An adapter is a small plug between the hub and a teammate's module.

**Analogy:** a travel plug adapter. The charger (your module) and the wall socket (the hub) both work; they just don't fit. The adapter sits in between, and neither side changes.

Each adapter has **the hub's calls on the outside** (see `Modules` in `../hub.py`) and **calls into the owner's code on the inside**. The hub-side half of every adapter is done and tested. What's left is the owner's half, written as TODOs with tests that describe "done."

## Status

| Adapter | Owner | Hub side | Owner side |
|---|---|---|---|
| `claw_adapter.py` | Hudson (firmware), Sriram (`packet.py`) | ✅ Done | ✅ Works with today's code. Never waits; CLOSED = reply + servo travel time; no reply = FAULT |
| Flight (not yet) | Hudson (`movement.py`) | ⬜ Next | ⬜ `go_to`, status checks, command confirmations |

## How "done" is checked

Owner TODOs have tests marked `xfail` ("expected to fail"). For example:

```python
@pytest.mark.xfail(strict=True, reason="TODO (Ani): implement parse_instruction")
def test_parse_target_color():
    assert parse_instruction("find the red cube") == {"kind": "target", "color": CubeColor.RED}
```

- While the TODO isn't done, pytest shows it as `x` (expected), and the suite stays green.
- Once the code works, the test **passes**, and `strict=True` makes pytest flag it. That's the signal to delete the `xfail` line. The test is now a normal guard.

Run them:

```bash
python -m pytest tests/test_claw_adapter.py tests/test_payload_adapter.py \
                 tests/test_voice_adapter.py tests/test_camera_adapter.py -v
```

## Rules every adapter follows

- **Never wait.** Send and return; check progress on the next call. A wait freezes the hub, including the emergency check.
- **Field coordinates** (meters from the start-zone corner) on the hub side.
- **Capture time, not "now,"** on anything seen by a sensor.

## Notes from the code review

- `claw/claw-jetson/` has a hyphen, so Python can't import it by name. The claw adapter loads `packet.py` by file path. Renaming the folder to `claw_jetson` would be cleaner.
- The claw firmware currently acts on packets with a bad checksum (`main.cpp`, line 42). Worth fixing before relying on it.
- The claw has no sensor, so `has_cube()` can only report "closed"; it can't notice a dropped cube. Isaac's report marks "code can recognize when the cube has been picked up" as done, so whatever does that should feed `has_cube()`.
