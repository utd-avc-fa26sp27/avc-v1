# Search: Snake Planner

`snake_planner.py` tells the drone where to fly to find a cube, and reports when it has found one.
It implements [`docs/search-interface-contract.md`](../docs/search-interface-contract.md).

## What's in this folder

| File | What it is |
|---|---|
| `snake_planner.py` | The planner. The only file the command center hub uses. |
| `plot_snake.py` | Draws one simulated search run as a picture. Demo and debugging only. |
| `snake_search_demo.sh` | Runs `plot_snake.py` on a set of common scenarios and edge cases. |
| `plots/` | Where the pictures go (git-ignored). |

Tests live in [`tests/test_snake_planner.py`](../tests/test_snake_planner.py).

## What it does

The drone sweeps the field in a snake (lawnmower) pattern: long legs along x, a short step over in y, then back the other way.

```
 y ↑
    +--------------->    leg 2
    |
    +---------------+    leg 1
                    |
   [S]--------------+    leg 0
                      → x
```

Every cycle (~10 Hz), the hub hands the planner the drone's position and what the camera saw. The planner answers with one of four statuses:

| Status | Meaning | Hub does |
|---|---|---|
| `SEARCHING` | Still sweeping | Fly to `waypoint` |
| `TARGET_LOCATED` | Target cube confirmed | Approach `target_pos` |
| `COVERAGE_COMPLETE` | Route finished, no target (`COVERAGE_LIMITED` event = some of the field was unreachable) | Decide: second pass or abort |
| `HOLD` | Position is missing, stale, or garbled | Hover |

The planner is pure computation. It never reads sensors, sends flight commands, sleeps, or reads the clock. That's why it can be tested on a laptop with no drone.

## "It's just a snake. Why is the file so big?"

The snake itself is about 40 lines. The rest is what the contract and the Rules document require on top of it, plus comments.

| Part | Approx. lines | Why it's needed |
|---|---|---|
| Basic snake (legs, alternating direction) | ~40 | The pattern itself |
| Avoid zones: route building | ~450 | The leader can ban areas. The drone must never fly through one: around zones mid-leg, past zones on walls, between legs, and when zones cut the field in two. |
| Avoid zones: rejoining mid-flight | ~95 | A zone can be added while the drone is flying. The way back onto the new route must not cross it. |
| Input checks | ~40 | Other modules can send bad data: NaN from the depth camera, clocks that disagree, the same camera frame twice. |
| Detection confirmation and memory | ~75 | One blurry frame must not send the drone after the wrong cube. A cube counts only after 3 new frames in a row see it in the same spot. |
| Appendix B events | ~25 | The Rules require logging when destinations are discovered. |
| Comments and docstrings | a large share | Written so any teammate can read and change it. |

**Analogy:** A lawnmower is simple. A lawnmower that must skip flower beds someone points to mid-mow, double-check before declaring "found it," and keep a logbook is not.

### The one number to know: 0.6 m clearance

The route stays 0.6 m from every avoid zone. That's not a guess on its own; it's built from parts in the code:

```
0.3 m  the drone turns toward the next waypoint this early, cutting corners
0.2 m  position error (no GPS)          ┐ safety buffer, 0.3 m
0.1 m  overshoot on turns               ┘ (estimates until measured)
─────
0.6 m  clearance
```

## How it's tested

110 tests, about 1 second. From the repo root:

```bash
pip install pytest matplotlib    # once
python -m pytest -v
```

| Kind | Example | What it proves |
|---|---|---|
| **Behavior** | "2 sightings: still searching. 3rd: located." | Each contract rule works |
| **Input checks** | NaN position, stale frame, same frame sent 3 times, pose from the future | Bad data from other modules can't break the rules |
| **Outcome** | Fly the whole route, then check every 25 cm grid point was within camera range | The pattern actually achieves the mission goal |
| **Outcome** | Check 200 points along every flight segment for avoid-zone entry, over hundreds of random zone layouts | The drone never crosses a banned area |
| **Realistic flight** | A simulated drone flies at 1 m/s, cuts corners like the real one, and has zones added mid-flight | It never comes within 0.3 m of a zone, even between waypoints |
| **Timing** | Worst-case `update` under 20 ms | Fits the hub's 10 Hz loop |

The outcome tests use their own geometry, not the planner's, so a bug in the planner can't hide by agreeing with itself. Teammate reviews have found several real bugs this way; each now has a test.

## See it

```bash
bash search/snake_search_demo.sh
```

Draws 13 scenarios (open field, target found, zones on walls and corners, zones that cut the field) into `search/plots/`.

## Using it

```python
from search.snake_planner import SnakePlanner
from command_center.types import CubeColor, Pose

planner = SnakePlanner(field_width=13.716, field_length=13.716,
                       altitude=1.3, spacing=2.0, margin=1.0)
planner.set_target(CubeColor.YELLOW)
planner.set_avoid([(5.0, 4.0, 8.0, 6.0)])          # (x0, y0, x1, y1), meters

result = planner.update(pose, detections, now)      # every cycle
if result.status == "SEARCHING":
    fly_to(result.waypoint)
for event in result.events:
    log(event)                                       # Appendix B
```

All positions are meters in the field frame: origin at the start-zone corner, x and y along the walls, z up. Detections must carry the time their image was captured.

## Not proven yet

Tests prove the plan works on paper. These still need real-world checks:

- **Camera footprint (Q4).** The tests assume the camera sees `spacing / 2` to each side. `altitude` and `spacing` must come from measuring what the ZED actually sees.
- **Position accuracy (Q6).** The 0.2 m position-error and 0.1 m overshoot budgets are estimates. Measure them, then update the constants.
- **Autopilot corner cutting.** ArduPilot may cut corners on its own; check the real margin in SITL.
- **Detections in the field frame (Q2).** The planner assumes CV already converts camera pixels to field coordinates.

## Known limitations

- When zones cut the field, the unreachable part is skipped, not swept by another route (logged as `COVERAGE_LIMITED`).
- If a zone covers the drone mid-flight, or there's no safe way back to the route, the route ends; the hub decides what's next (Q7).
- Changing avoid zones mid-flight may re-fly part of the current leg.
- A waypoint the drone can never get within 0.3 m of (wind, drift) leaves it `SEARCHING` forever; the command center hub's mission clock must catch this.
- Assumes one cube per color (Q8). A false confirmation can't be cleared.
- A target cube inside an avoid zone is still reported; the hub must not fly into the zone to reach it.