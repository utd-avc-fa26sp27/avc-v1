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
 BEFORE PICKUP ──leader names a new color──► SEARCH (or TAKEOFF first, if on the ground)
```

**Why it matters:** the drone can't do two jobs at once. It can't search while picking up a cube, because the PICKUP step never runs the search.

**Three ideas worth knowing:**
- **The drone remembers whether it has the cube.** That's how TAKEOFF knows whether to go search or go home.
- **A step can restart itself** (the ↻ retries). That means "try again from the beginning," e.g. close the claw again. SEARCH doesn't need one: SEARCH keeps going by itself until it finds the cube or has covered the field.
- **A new color is acted on right away, but only before pickup.** Search remembers every cube it has seen, so it can go straight back to one. Once the drone holds a cube, a new color is ignored and logged.

## How it works

About 10 times a second, the hub:

1. Checks where the drone is and listens for new voice commands.
2. **Checks two rules first, from any step:** emergency (abort or time ran out) and cube dropped.
3. Runs only the current step's job (e.g. in SEARCH: ask Search where to fly).
4. If that job reports something ("cube found"), moves to the next step and writes a log line.

## Files

| File | What it is |
|---|---|
| `hub.py` | The hub: the list of steps, the arrows between them, each step's job, and tuning numbers |
| `mission_config.py` | Mission settings: field, start corner, time limit, altitudes (see [config.md](config.md)) |
| `mission_setup.py` | Builds Search and the voice adapter from the same settings |
| `field_frame.py` | Converts between our field coordinates and the autopilot's (NED). Ready for the flight adapter |
| `fakes.py` | Pretend modules for tests. `FakeFlight` also flies the drone in the simulation |
| `types.py` | Shared data shapes (position, camera sighting, search result) |
| `FSM_Draft_2.png` | Isaac's diagram |
| `adapters/` | Plugs between the hub and each teammate's real code (see `adapters/README.md`) |
| `../tests/test_hub.py` | Flies whole pretend missions and checks the hub behaves |
| `../main.py` | Builds everything and runs a mission (see [main.md](main.md)) |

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
| A different mission setting (altitude, time limit, field, start corner) | A file in `config/`. No code change |
| A different tuning number (retries, timeouts, how close is "centered") | The settings at the top of `hub.py` |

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

Each module plugs into a "slot" through an adapter. A real module can replace a simulated one as long as it offers the calls below. The full list is in `Modules` in `hub.py`.

| Slot | Originally built by | Calls the hub makes | Today |
|---|---|---|---|
| Search | James | `set_target`, `set_avoid`, `update`, `forget_cube` (see [the contract](search-interface-contract.md)) | Real |
| Pose (where the drone is) | Not built yet | `get_pose(now)`, in field coordinates | Simulated |
| Camera | Isaac (vision model) | `get_detections(now)`: cubes seen, field coordinates, with capture time<br>`get_offset(target, now)`: how far the drone is from a cube (by color) or the start marker, or nothing if not in view | Real adapter and model, on stored photos. No ZED camera yet |
| Voice | Ani | `get_commands(now)`: e.g. `{"kind": "target", "color": CubeColor.YELLOW}`, `{"kind": "start"}`, `{"kind": "avoid", "zones": [...]}`, `{"kind": "abort"}` | Real adapter. Typed, scripted, or the BrainChip path |
| Flight | Hudson (`movement/movement.py`) | `prepare()` (connect, guided mode, arm), `preflight_status()`<br>`takeoff`, `go_to`, `hold`, `land`<br>`is_airborne()` (off the ground), `has_arrived()` (reached the last target or takeoff height), `has_landed()` | Simulated. **No adapter yet** |
| Claw | Hudson, Sriram | `send_open`, `send_close`; `get_state` → `OPEN`, `CLOSED`, `MOVING`, or `FAULT` (`UNKNOWN` before the first command); `has_cube` | Real adapter, with a simulated or real board |
| Payload (NFC reader) | Sriram | `start_read`; `get_result` → nothing yet, the message, or `FAILED`; `report_message` (send the message to the leader) | Real adapter, with a simulated or real board. `report_message` only logs |

**Rules for every module:**
- **Calls return right away.** "Go to (5, 3)" starts the move; the hub checks "arrived?" on later cycles. A call that waits would freeze the hub, including the emergency check.
- **Positions are in field coordinates** (meters from the start-zone corner). Flight converts to the autopilot's own coordinates (MAVLink NED) inside itself.

### What the flight adapter needs

This is the main job left. `movement.py` can connect, change mode, arm, take off, land and move. Still needed:

- **Never waiting.** Most of `movement.py`'s commands wait for the flight controller to answer: up to 3 seconds each, and `connect()` has no time limit at all. The hub can't call them directly. Run them on a background thread, or send the command and check for the answer on later cycles.
- **`go_to` and `hold`.** `movement.py` moves by an amount ("1 m forward"), not to a position.
- **The status checks:** `preflight_status`, `is_airborne`, `has_arrived` and `has_landed`.
- **The drone's position,** from the flight controller, for the pose slot.
- **Coordinate conversion,** using `field_frame.py`.

`FakeFlight` in `fakes.py` shows the expected behavior. See [movement.md](movement.md) for what each function does, and the [lab checklist](lab_checklist.md) before flying.

## Running it

```bash
python main.py --window                       # everything simulated
python main.py --window --claw /dev/ttyUSB0   # the real claw closes at Pickup
```

All options are in [main.md](main.md).

## Running the tests

From the repo root:

```bash
python -m pytest tests/test_hub.py -v
```

These tests fly whole pretend missions: success, no cube found, pickup and NFC retries (and giving up), failed arming, abort on the same cycle, the 7-minute limit, a target change, and a dropped cube in the air and on the ground. They also check that Search only runs during SEARCH and that a broken transition table is caught.

## Still to decide

- Whether the camera gives a good enough position without GPS (blocks `go_to` and pose)
- What actually detects a dropped cube (`has_cube` is a placeholder)
- How "centered" is measured, and how close is close enough (camera, AprilTag?)
- What the NFC message contains, and how it reaches the leader
- After a drop, Search continues its sweep where it left off, so a cube dropped in an already-swept area may not be found (needs a "fresh sweep" option in Search)
- Numbers: altitudes, retry counts, timeouts (marked `PLACEHOLDER` in the code)
