# Command Center Hub

The drone's "brain." It decides **what the drone is doing right now** and tells each part of the drone what to do.

**Analogy:** an air traffic controller. It doesn't fly the plane, see the runway, or load the cargo. It knows what phase the flight is in, tells each crew member their next job, and keeps the logbook.

## The mission, step by step

The drone is always in exactly **one** step (a "state"). It moves to the next step only when something specific happens. This follows Isaac's draft 2 (`FSM_Draft_2.png`).

```
 Boot ─► STANDBY ──color + start──► TAKEOFF ──no cube yet──► SEARCH ──cube found──► CENTER ON CUBE
                                      ▲   │                                                │
                                      │  have cube                                      centered
                                      │   ▼                                                ▼
                                      │  RETURN ──arrived──► CENTER ON START ──centered──► LAND
                                      │                                                    │
                                      │                       landed at start ◄────────────┤
                                      │                             ▼                 landed at cube
                                      │                          FINISH                    ▼
                                      └──────── NFC read (or 3 retries) ── READ NFC ◄── PICKUP
                                                                          (retry ↻)    (retry ↻)

 ANY STATE ──abort / 7-minute limit──► EMERGENCY LAND ──► FINISH
 ANY STATE AFTER PICKUP ──cube dropped──► SEARCH (or TAKEOFF first, if on the ground)
```

**Why it matters:** the drone can't do two jobs at once. It can't search while picking up a cube, because the PICKUP step never runs the search.

**Two ideas worth knowing:**
- **The drone remembers whether it has the cube.** That's how TAKEOFF knows whether to go search or go home.
- **A step can restart itself** (the ↻ retries). That means "try again from the beginning," e.g. close the claw again. SEARCH doesn't need one: sweeping the field over and over is just what SEARCH does.

## How it works

About 10 times a second, the hub:

1. Checks where the drone is and listens for new voice commands.
2. **Checks two rules first, from any step:** emergency (abort or time ran out) and cube dropped.
3. Runs only the current step's job (e.g. in SEARCH: ask Search where to fly).
4. If that job reports something ("cube found"), moves to the next step and writes a log line.

## Files

| File | What it is |
|---|---|
| `hub.py` | The hub: settings, the list of steps, the arrows between them, each step's job |
| `fakes.py` | Pretend versions of the other modules, so the hub runs on a laptop today |
| `types.py` | Shared data shapes (position, camera sighting, search result) |
| `FSM_Draft_2.png` | Isaac's diagram |
| `adapters/` | Plugs between the hub and each teammate's real code (see `adapters/README.md`) |
| `../tests/test_hub.py` | Flies whole pretend missions and checks the hub behaves |
| `../demo/claw_mission_demo.py` | A pretend mission that drives the **real claw** (Option A demo) |

## Changing the mission

Every arrow lives in one table in `hub.py`:

```python
TRANSITIONS = {
    State.SEARCH: {"cube_found": State.CENTER_ON_CUBE, "search_exhausted": State.RETURN},
    ...
}
```

| Team decides... | Change |
|---|---|
| A different arrow | One line in `TRANSITIONS` |
| A new step | Add it to `State`, give it a row in `TRANSITIONS`, write its `enter_<step>()` (runs once) and/or `tick_<step>()` (runs every cycle) |
| A different number (altitude, retries, timeouts, home spot) | The settings at the top of `hub.py` |

A typo in the table (a misspelled step, a missing row) stops the hub before takeoff, not mid-flight.

## Not in draft 2 yet (marked `SUGGESTED` in the code)

Each is one line to remove if the team disagrees.

| Suggestion | Why |
|---|---|
| SEARCH gives up (field swept) → RETURN | Otherwise the drone can search forever |
| CENTER ON CUBE: cube lost or timeout → SEARCH | Otherwise it can hover forever |
| PICKUP: give up after 3 tries → TAKEOFF → SEARCH | Draft 2's retry loop has no limit |
| CENTER ON START: timeout → land anyway | Better to land slightly off-center than never land |
| STANDBY needs a start command too, not just a color | Saying a color shouldn't launch the drone |
| Arming fails → stay in STANDBY and say so | Arming really can fail ArduPilot's pre-arm checks |

## Plugging in real modules

Each module plugs into a "slot." Today only Search is real; the rest are fakes. A real module replaces its fake as long as it offers the calls below. **These calls are the draft contracts; owners, push back if they don't fit.**

| Slot | Owner | Calls the hub makes |
|---|---|---|
| Search | James | `set_target`, `set_avoid`, `update`, `forget_cube` (see `docs/search-interface-contract.md`) |
| Pose (where the drone is) | TBD | `get_pose(now)`, in field coordinates |
| Camera | Naomi | `get_detections(now)`: cubes seen, field coordinates, with capture time<br>`get_offset(target, now)`: how far the drone is from a cube (by color) or the start marker, or nothing if not in view |
| Voice | Ani | `get_commands(now)`: e.g. `{"kind": "target", "color": "yellow"}`, `{"kind": "start"}`, `{"kind": "avoid", "zones": [...]}`, `{"kind": "abort"}` |
| Flight | Hudson (`movement/movement.py`) | `prepare()` (connect, guided mode, arm), `preflight_status()`<br>`takeoff`, `go_to`, `hold`, `land`<br>`is_airborne()` (off the ground), `has_arrived()` (reached the last target or takeoff height), `has_landed()` |
| Claw | Hudson / Sriram | `send_open`, `send_close`; `get_state` → `OPEN`, `CLOSED`, `MOVING`, or `FAULT`; `has_cube`. **Real today, via `adapters/claw_adapter.py`.** |
| Payload (RFID/NFC reader) | Sriram | `start_read`; `get_result` → nothing yet, the message, or `FAILED`; `report_message` (send the decoded message to the ground station) |

**Rules for every module:**
- **Calls return right away.** "Go to (5, 3)" starts the move; the hub checks "arrived?" on later cycles. A call that waits would freeze the hub, including the emergency check.
- **Positions are in field coordinates** (meters from the start-zone corner). Flight converts to the autopilot's own coordinates (MAVLink NED) inside itself.

**Flight today:** `movement.py` already has connect, arm, guided mode, takeoff and land, all returning right away. Still needed: `go_to`, `hold`, the three status checks, command confirmations, and the coordinate conversion.

## Running the demo

```bash
python demo/claw_mission_demo.py --claw-port /dev/ttyUSB0   # real claw (ESP32 on USB)
python demo/claw_mission_demo.py                            # pretend claw, no hardware
python demo/claw_mission_demo.py --record demo/backup.mp4   # render a backup video
```

The hub flies a pretend mission (Search is real) and, at **Pickup**, the real claw closes. A window shows the field, the drone, the current state and the claw; the terminal prints every state change.

## Running the tests

From the repo root:

```bash
python -m pytest tests/test_hub.py -v
```

26 tests fly whole pretend missions: success, no cube found, pickup and NFC retries (and giving up), failed arming, abort on the same cycle, the 7-minute limit, and a dropped cube in the air and on the ground. They also check that Search only runs during SEARCH and that a broken transition table is caught.

## Still to decide

- Who provides the drone's position without GPS (blocks `go_to` and pose)
- What actually detects a dropped cube (`has_cube` is a placeholder)
- How "centered" is measured, and how close is close enough (camera, AprilTag?)
- What the NFC message contains and what we do with it
- After a drop, Search continues its sweep where it left off, so a cube dropped in an already-swept area may not be found (needs a "fresh sweep" option in Search)
- Numbers: altitudes, home position, retry counts, timeouts
