# Search: Snake Planner

`snake_planner.py` tells the drone where to fly to find a cube, and reports when it has found one.
It implements [`docs/search-interface-contract.md`](../docs/search-interface-contract.md).

## What it does

The drone sweeps the field in a snake (lawnmower) pattern: long legs along x, a short step over in y, then back the other way.

```
 y ↑
    +--------------->    leg 2
    |
    +---------------+    leg 1
                    |
   [S]--------------+    leg 0
                      -> x
```

Every cycle (~10 Hz), the hub hands the planner the drone's position and what the camera saw. 

The planner answers with one of four statuses:

| Status | Meaning | Hub does |
|---|---|---|
| `SEARCHING` | Still sweeping | Fly to `waypoint` |
| `TARGET_LOCATED` | Target cube confirmed | Approach `target_pos` |
| `COVERAGE_COMPLETE` | Whole field swept, no target | Decide: second pass or abort |
| `HOLD` | Position is missing or stale | Hover |

The planner is pure computation. It never reads sensors, sends flight commands, sleeps or reads the clock. 
That's why it can be tested with no drone.

## Code Overview

The snake search code itself is about 40 lines. 
The rest is what the contract and the Rules document require plus comments.

| Part | Why it's needed |
|---|---|
| Basic snake (legs, alternating direction) | The pattern itself |
| Avoid zones: detours within a leg and side-steps between legs | The leader can ban areas mid-mission. The drone must never fly through one, including during the hop between legs. |
| Detection confirmation | One blurry frame must not send the drone after the wrong cube. A cube counts only after 3 consecutive sightings in the same spot. |
| Memory of cubes seen | If the leader asks for a color already seen, the planner answers right away instead of re-sweeping. |
| Pose check (HOLD) | Never steer on bad or old position data. |
| Appendix B events |  The Rules require logging when destinations are discovered. |

## How it's tested

[`tests/test_snake_planner.py`](../tests/test_snake_planner.py) (31 tests, under 1 second). Run from the repo root:

```bash
python -m pytest -v
```

| Kind | Example | What it proves |
|---|---|---|
| **Behavior** | "2 sightings: still searching. 3rd: located." | Each contract rule works |
| **Outcome** | Fly the whole route, then check every 25 cm grid point of the field was within camera range | The pattern actually achieves the mission goal |
| **Outcome** | Check 200 points along every flight segment for avoid-zone entry | The drone never crosses a banned area, not just at waypoints but between them |
| **Timing** | Worst-case `update` under 20 ms | Fits the hub's 10 Hz loop |

The outcome tests use their own geometry, not the planner's, so a bug in the planner can't hide by agreeing with itself. One of them already caught a real bug (step-overs flying through zones), which is now fixed.

## Using it

```python
pip install pytest matplotlib

from search.snake_planner import SnakePlanner
from mission_control.types import CubeColor, Pose

planner = SnakePlanner(field_width=13.716, field_length=13.716,
                       altitude=1.3, spacing=2.0, margin=1.0)
planner.set_target(CubeColor.YELLOW)
planner.set_avoid([(5.0, 4.0, 8.0, 6.0)])          # (x0, y0, x1, y1), meters

result = planner.update(pose, detections, now)      # every cycle
if result.status == "SEARCHING":
    fly_to(result.waypoint)
```

All positions are meters in the field frame: origin at the start-zone corner, x and y along the walls, z up.

## Not proven yet

Tests prove the plan works on paper. These still need real-world checks:

- **Camera footprint (Q4).** The tests assume the camera sees `spacing / 2` to each side. `altitude` and `spacing` must come from measuring what the ZED actually sees.
- **Pose accuracy.** With no GPS, how far position drifts during a sweep is unknown.
- **Detections in the field frame (Q2).** The planner assumes CV already converts camera pixels to field coordinates.

## Known limitations

- A detour inside a leg could cross a second, nearby zone.
- If zones leave no room on either side, the planner keeps the straight path.
- Changing avoid zones mid-flight restarts the current leg from its beginning.
- Assumes one cube per color.
