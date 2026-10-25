# Search Interface Contract (v0.1 draft)

Owner: James Shaw
Pattern: **snake**. It's a Python class that runs inside the Jetson.
Pure computation, meaning the search doesn't read sensors, send flight commands or wait on anything.

## Frame
This is the coordinate frame, the agreed upon "ruler" for position data. It fixes where (x: 0, y: 0, z: 0) is, which way the axes point and what unit a number is in.

It's one shared grid painted on the competition floor. Every module describes positions on that grid. Like on a chessboard "e4" means the same square to both players. The field frame here is the "chessboard" for our drone.

Units: meters, radians.

Field frame: origin at the start-zone corner, x and y along the walls, z up, yaw 0 = +x (turning counter-clockwise, seen from above, is positive).

Field defaults to 13.716 m square (15 yards), configurable. The flight wrapper converts to NED (the MAVLink convention), not Search.

```
y ↑ (meters)
13.7 +------------------------+
     |                        |
     |        🟨 (6.4, 2.0)   |
     |                        |
   0 |[S]                     |
     +------------------------+> x (meters)
     0                      13.7
```

## API
The complete list of ways the mission controller can talk to Search.

```python
# SnakePlanner: creates the planner object with the field size and sweep settings.
#   Called once before takeoff.
planner = SnakePlanner(field_w, field_l, altitude, spacing, margin)  # Spacing/altitude TBD.

# set_target: says which cube color to find. None clears the target (search continues,
#   TARGET_LOCATED is never returned). Called any time.
planner.set_target(color | None)  # Takes effect next update.

# set_avoid: says which rectangles of the field to stay out of. Replaces the previous
#   list. Called any time.
planner.set_avoid(rects)  # List of (x0, y0, x1, y1), field frame.

# update: hands Search the drone's position and what the camera sees and asks where to
#   go next. Called every cycle, about 10 Hz.
result = planner.update(pose, detections, now)

# Pose, Detection, SearchResult are just plain data container objects.
Pose(x, y, z, yaw, valid, timestamp)                  # Input to update.
Detection(color, x, y, z, confidence, timestamp)      # Field frame. Input to update.
SearchResult(status, waypoint, target_pos, progress, events)  # Output from update.
```
`color` is `red | blue | yellow | black`. `waypoint` and `target_pos` are `(x, y, z)` or `None`. `progress` is 0 to 1.

| `status` | Hub does |
|---|---|
| `SEARCHING` | Fly to `waypoint` |
| `TARGET_LOCATED` | Leave search, approach `target_pos` |
| `COVERAGE_COMPLETE` | Hub decides (second pass or abort) |
| `HOLD` | Hover. Pose is invalid or older than 0.5 s |

## Rules
This is the behavior Search promises. The API says what goes in and out and the rules say what Search does in between.

1. **Snake:** fly long legs along x, step over by `spacing` in y then fly back the other way. Search outputs one waypoint per leg end (and one per step-over). Count a waypoint as reached when you're within 0.3 m of it.

```
 y=2s   ┌──────────────>    leg 3 (→)
        │
 y=1s   └──────────────┐    leg 2 (←)
                       │
 y=0    [S]────────────┘    leg 1 (→)
        x=0         x=max
```

2. **Stay in bounds:** never output a waypoint outside the field minus `margin` or inside an avoid rectangle. If a leg would cross an avoid rectangle, skip that segment and resume on the far side if reachable, otherwise stop and log COVERAGE_LIMITED.
This keeps the drone off the walls and out of leader-banned zones.

3. **Confirm before claiming:** report the target only after 3 consecutive `update` calls that each contain a matching detection of the right color, each with confidence at least 0.6 and within 0.3 m of each other.
This prevents the drone from committing on one blurry image because a false detection would make the drone descend on the wrong thing.

4. **Remember every cube seen:** `set_target()` on an already-seen color returns `TARGET_LOCATED` on the next update.
Search keeps a list of every cube it has spotted. If the leader changes the target to a color already on the list then the next `update` returns `TARGET_LOCATED` right away. This makes Challenge 3 fast because the drone doesn't re-sweep a field it already scanned.

5. **Deterministic:** the same sequence of calls gives the same outputs, with no randomness.
We can re-play a test or a flight log and get the same behavior.

6. **`events` for the Appendix B log:** `SEARCH_STARTED`, `CUBE_SEEN`, `TARGET_CHANGED`, `TARGET_LOCATED` (each with color, x, y, elapsed time), `COVERAGE_LIMITED`.
The Rules document requires Appendix B logging of destination discovery. Search logs it because Search owns the list of cubes seen.

Called at about 10 Hz by the hub. Must finish in under 20 ms.

## Example
One worked call: what the hub sends in and what Search sends back.
Use it to check readings of the API and as a ready-made test case for mocks.

Input: `{"now": 12.4, "pose": {"x": 3.2, "y": 1.1, "z": 1.3, "yaw": 0, "valid": true, "timestamp": 12.35}, "detections": [{"color": "yellow", "x": 6.4, "y": 2.0, "z": 0.08, "confidence": 0.93, "timestamp": 12.3}]}`

Output: `{"status": "SEARCHING", "waypoint": [12.7, 1.1, 1.3], "target_pos": null, "progress": 0.18, "events": [{"name": "CUBE_SEEN", "color": "yellow", "x": 6.4, "y": 2.0}]}`

## Done when
Sim covers the full field with no gaps. A stale pose returns `HOLD` within one cycle. No waypoint is ever out of bounds or inside an avoid rect. A mock can be written from this page alone.

## Open questions
- Q1: Rover location. The abstract says "objective area", the solution text says "starting area". I assume the start zone, so origin = start-zone corner. (Jonathan, Marta?)
If the origin is the wrong corner then every coordinate is mirrored or shifted.

- Q2: Who converts detections from camera frame to field frame? (Naomi?)
Search assumes detections already arrive in the field frame. If nobody owns the conversion then the pipeline breaks.

- Q3: Who owns obstacle-avoiding routing to a located cube? (Team?)
Search stops at `TARGET_LOCATED` so someone else must plan the path.

- Q4: What `altitude` and `spacing` do we use? Camera footprint minus about 20% overlap. (Aiden, Naomi?)
Wider spacing means a faster search with possible gaps. Narrower spacing means full coverage but a longer flight. The time limit is 7 minutes.

- Q5: How do "go to the southwest quarter" style phrases map to field axes? (Marta?)
Voice commands use words on a compass but Search uses x and y.
