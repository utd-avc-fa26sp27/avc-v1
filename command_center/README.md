# Command Center Hub

The Command Center Hub (Jetson) decides **what the drone is doing right now** and tells each part of the drone what to do.

## The Mission

The drone is always in exactly **one** state. It only moves to the next state when something specific happens.

For example:
```
 IDLE ──start──► TAKEOFF ──airborne──► SEARCH ──cube found──► APPROACH
                                         │                       │
                                   field fully searched       arrived
                                         ▼                       ▼
              DONE ◄──landed── LAND ◄──arrived── RETURN ◄──claw closed── PICKUP

 ANY STEP ──"abort" or 7-minute limit──► ABORT (land now) ──► DONE
```

> These steps are a **draft**. The final ones come from finiate state machine diagram and the AVC Rules document.

## How it works

About 10 times a second, the hub:

1. Checks where the drone is and listens for new commands.
2. **Checks for abort first.** If someone said "abort" or time ran out, it lands right away.
3. Runs only the current step's job (e.g. in SEARCH: ask Search where to fly).
4. If that job reports something ("cube found"), moves to the next step and writes a log line.

## Files

| File | What it is |
|---|---|
| `hub.py` | The hub: the list of steps, the arrows between them, and each step's job |
| `fakes.py` | Pretend versions of the other modules, so the hub runs on a laptop today |
| `types.py` | Shared data shapes (position, camera sighting, search result) |
| `../tests/test_hub.py` | Flies whole pretend missions and checks the hub behaves |

## Changing the Mission

Every arrow in the diagram lives in one table in `hub.py`:

```python
TRANSITIONS = {
    State.SEARCH: {"target_located": State.APPROACH, "coverage_complete": State.RETURN},
    ...
}
```

| Team decides... | Change |
|---|---|
| A different arrow | One line in `TRANSITIONS` |
| A new step | Add it to `State`, give it a row in `TRANSITIONS`, write its `enter_<step>()` (runs once) and/or `tick_<step>()` (runs every cycle) |
| A different number (altitude, time limit, home spot) | The settings at the top of `hub.py` |

A typo in the table (a misspelled step, a missing row) stops the hub before takeoff, not mid-flight.

## Plugging in Real Modules

Each module plugs into a "slot." Today Search is real; the rest are fakes. A real module replaces its fake as long as it offers the calls below. **These calls are the draft contracts; owners, push back if they don't fit.**

| Slot | Owner | Calls the hub makes |
|---|---|---|
| Search | James | `set_target`, `set_avoid`, `update` (see `docs/search-interface-contract.md`) |
| Pose (where the drone is) | TBD | `get_pose(now)` |
| Camera | Naomi | `get_detections(now)`: cubes seen, in field coordinates, with capture time |
| Voice | Ani | `get_commands(now)`: e.g. `{"kind": "start"}`, `{"kind": "target", "color": "yellow"}`, `{"kind": "avoid", "zones": [...]}`, `{"kind": "abort"}` |
| Flight | Isaac / ECE | `takeoff`, `go_to`, `hold`, `land`; `is_airborne`, `has_arrived`, `has_landed` |
| Claw | Hudson / Sriram | `send_open`, `send_close`; `get_state` → `OPEN`, `CLOSED`, `MOVING`, or `FAULT` |

**One rule for every module:** calls must return right away. "Go to (5, 3)" starts the move; the hub checks "arrived?" on later cycles. A call that waits would freeze the hub, including abort.

## Running the Tests

From the repo root:

```bash
python -m pytest tests/test_hub.py -v
```

They fly full pretend missions (success, nothing found, claw failure), check abort works from any step on the same cycle, and confirm Search only runs during SEARCH.

## Still to decide (placeholders in the code)

- The steps after a cube is found (approach, pickup, return): Finiate state machine diagram, Rules doc.
- What abort does: land in place, or fly home first?
- Pickup height, home position, takeoff height.
- Claw timing: how long open/close takes, how long to wait for a reply.
- Who provides the drone's position (no GPS).