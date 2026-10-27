# Search Interface Contract (v0.4 draft)

Owner: James Shaw
Pattern: **snake**. It's a Python class that runs inside the Jetson.
Pure computation, meaning the search doesn't read sensors, send flight commands or wait on anything.

**Changes since v0.3:** clearance rule (Rule 2), zones added mid-flight, zones that cut the field, input checks (new "What Search expects" section), `CUBE_SEEN` fires on confirmation, new `COVERAGE_LIMITED` event, examples corrected, open questions Q6–Q8.

## Frame
This is the coordinate frame, the agreed upon "ruler" for position data. It fixes where (x: 0, y: 0, z: 0) is, which way the axes point and what unit a number is in.

Units: meters, radians.

Field frame: origin at the start-zone corner, x and y along the walls, z up, yaw 0 = +x (turning counter-clockwise, seen from above, is positive).

Field defaults to 13.716 m square (15 yards), configurable. The flight wrapper converts to NED (the MAVLink convention), not Search.

```
y ↑
  +------------------------+
  |                        |
  |       the field        |
  |                        |
  |[S]                     |
  +------------------------+→ x
  ^ origin = start-zone corner
```

## API
The complete list of ways the command center controller can talk to Search.

```python
# SnakePlanner: creates the planner object with the field size and sweep settings.
#   Called once before takeoff. Raises ValueError on bad settings (not a finite
#   number, size/altitude/spacing <= 0, negative margin, margin too big).
planner = SnakePlanner(field_w, field_l, altitude, spacing, margin)  # Spacing/altitude TBD.

# set_target: says which cube color to find. None clears the target (search continues,
#   TARGET_LOCATED is never returned). Called any time.
planner.set_target(color | None)  # Takes effect next update.

# set_avoid: says which rectangles of the field to stay out of. Replaces the previous
#   list. Called any time, including mid-flight (see Rule 2).
planner.set_avoid(rects)  # List of (x0, y0, x1, y1), field frame.

# update: hands Search the drone's position and what the camera sees and asks where to
#   go next. Called every cycle, about 10 Hz.
result = planner.update(pose, detections, now)

# Pose, Detection, SearchResult are just plain data container objects.
Pose(x, y, z, yaw, valid, timestamp)                  # Input to update.
Detection(color, x, y, z, confidence, timestamp)      # Field frame. Input to update.
SearchResult(status, waypoint, target_pos, progress, events)  # Output from update.
```
`color` is `red | blue | yellow | black`. `waypoint` and `target_pos` are `(x, y, z)` or `None`. `progress` is 0 to 1 (share of waypoints done, not floor area).

| `status` | Hub does |
|---|---|
| `SEARCHING` | Fly to `waypoint` |
| `TARGET_LOCATED` | Leave search, approach `target_pos` |
| `COVERAGE_COMPLETE` | Hub decides (second pass or abort). If `COVERAGE_LIMITED` was logged, part of the field was never reachable. |
| `HOLD` | Hover. The pose can't be trusted (see below). |

## What Search expects from other modules
Bad data is treated as "don't trust it", never as an error.

| Input | Requirement | If not met |
|---|---|---|
| Pose | `valid`, all numbers finite, `timestamp` 0.5 s old or newer, and no more than 0.1 s ahead of `now` | `HOLD` that cycle |
| Detection | All numbers finite, `confidence` 0 to 1, `timestamp` = **when the image was captured**, 0.5 s old or newer, no more than 0.1 s ahead of `now` | That detection is ignored |
| Detection | Already converted to the field frame (Q2) | Search can't tell; positions will be wrong |
| `now` | Hub clock in seconds, finite | `HOLD` |

The camera may be slower than the hub. Passing the same frame again is fine: Search counts each frame (by `timestamp`) only once.

## Rules
This is the behavior Search promises. The API says what goes in and out and the rules say what Search does in between.

1. **Snake:** fly long legs along x, step over by `spacing` in y then fly back the other way. Search outputs one waypoint per leg end (and one per step-over). Count a waypoint as reached when you're within 0.3 m of it. (The drone then turns toward the next waypoint early, cutting each corner by up to 0.3 m. Rule 2's clearance accounts for that.)

```
 y=2s   ┌──────────────→    leg 3 (→)
        │
 y=1s   └──────────────┐    leg 2 (←)
                       │
 y=0    [S]────────────┘    leg 1 (→)
        x=0         x=max
```

2. **Stay in bounds, never cross a zone:** never output a waypoint outside the field minus `margin`, and never plan a path into an avoid rectangle.
   - **Clearance:** the route stays 0.6 m from every zone. That's the 0.3 m corner cut (Rule 1) plus a 0.3 m safety buffer (0.2 m position error + 0.1 m overshoot, both estimates until measured, Q6).
   - **Zone across a leg:** fly around it and resume on the far side. A zone touching a wall: skip that part of the leg, flying along the zone's edge if it's close.
   - **Zone that cuts the field** (e.g. wall to wall): sweep the reachable side only, then `COVERAGE_COMPLETE` with a `COVERAGE_LIMITED` event.
   - **Zone added mid-flight:** the drone rejoins the route from wherever it is without crossing the new zone. If no safe way back exists, or the zone covers the drone, the route ends (`COVERAGE_COMPLETE` + `COVERAGE_LIMITED`) and the hub decides (Q7).

   This keeps the drone off the walls and out of leader-banned zones. Missing some coverage is always preferred over crossing a zone.

3. **Confirm before claiming:** a cube counts as seen only after 3 consecutive `update` calls that each contain a matching detection from a **new camera frame**, each with confidence at least 0.6 and within 0.3 m of each other. A cycle with no matching detection, a `HOLD` cycle, or a jump of more than 0.3 m starts the count over. A repeated frame neither counts nor breaks the count.
This prevents the drone from committing on one blurry image because a false detection would make the drone descend on the wrong thing.

4. **Remember every cube seen:** `set_target()` on an already-seen color returns `TARGET_LOCATED` on the next update.
Search keeps a list of every cube it has confirmed. If the leader changes the target to a color already on the list then the next `update` returns `TARGET_LOCATED` right away. This makes Challenge 3 fast because the drone doesn't re-sweep a field it already scanned.

5. **Deterministic:** the same sequence of calls gives the same outputs, with no randomness.
We can re-play a test or a flight log and get the same behavior.

6. **`events` for the Appendix B log:** each with name, elapsed time since the first `update`, and color, x, y where they apply.
   - `SEARCH_STARTED`: first `update`.
   - `CUBE_SEEN`: a cube is confirmed (Rule 3), once per color.
   - `TARGET_CHANGED`: `set_target` changed the target.
   - `TARGET_LOCATED`: the target is confirmed, once per target.
   - `COVERAGE_LIMITED`: zones make part of the field unreachable (Rule 2). No color or position.

   The Rules document requires Appendix B logging of destination discovery. Search logs it because Search owns the list of cubes seen.

Called at about 10 Hz by the hub. Must finish in under 20 ms.

## Example
Numbers are illustrative. Real values depend on margin and spacing (Q4).

**1. Searching, cube confirmed but not the target.** This is the third consecutive `update` with a new yellow frame at the same spot, so yellow is confirmed and logged. Yellow isn't the target, so the sweep continues.

Input: `{"now": 12.4, "pose": {"x": 3.2, "y": 1.0, "z": 1.3, "yaw": 0, "valid": true, "timestamp": 12.35}, "detections": [{"color": "yellow", "x": 6.4, "y": 2.0, "z": 0.08, "confidence": 0.93, "timestamp": 12.3}]}`

Output: `{"status": "SEARCHING", "waypoint": [12.7, 1.0, 1.3], "target_pos": null, "progress": 0.07, "events": [{"name": "CUBE_SEEN", "color": "yellow", "x": 6.4, "y": 2.0, "elapsed": 12.4}]}`

**2. Target located.** The hub called `set_target("yellow")` earlier. This is the third consecutive `update` with a new yellow frame, so yellow is confirmed and, being the target, located.

Input: `{"now": 18.2, "pose": {"x": 6.0, "y": 1.0, "z": 1.3, "yaw": 0, "valid": true, "timestamp": 18.15}, "detections": [{"color": "yellow", "x": 6.4, "y": 2.0, "z": 0.08, "confidence": 0.91, "timestamp": 18.1}]}`

Output: `{"status": "TARGET_LOCATED", "waypoint": null, "target_pos": [6.4, 2.0, 0.08], "progress": 0.07, "events": [{"name": "CUBE_SEEN", "color": "yellow", "x": 6.4, "y": 2.0, "elapsed": 18.2}, {"name": "TARGET_LOCATED", "color": "yellow", "x": 6.4, "y": 2.0, "elapsed": 18.2}]}`

Search stops issuing search waypoints. The hub (or the Q3 owner) takes `target_pos` from here.

## Done when
- Sim covers the full reachable field with no gaps.
- A bad pose (invalid, stale, future-dated, or not a number) returns `HOLD` within one cycle.
- No waypoint is ever out of bounds or inside an avoid zone, and no planned path crosses one, across hundreds of random zone layouts.
- A simulated drone that flies at speed and cuts corners never comes closer than the 0.3 m safety buffer to a zone, including after a zone is added mid-flight.
- A mock can be written from this page alone.

## Open questions
- Q1: Rover location. The abstract says "objective area", the solution text says "starting area". I assume the start zone, so origin = start-zone corner. (Jonathan, Marta?)
- Q2: Who converts detections from camera frame to field frame? Detections must also carry the image's capture time. (Naomi?)
- Q3: Who owns obstacle-avoiding routing to a located cube? (Team?)
- Q4: What `altitude` and `spacing` do we use? Camera footprint minus about 20% overlap. (Aiden, Naomi?)
- Q5: How do "southwest quarter" style phrases map to field axes? (Marta?)
- Q6: How accurate is the drone's position without GPS? The 0.2 m position-error and 0.1 m overshoot budgets in Rule 2 are estimates until measured. (Localization owner, TBD)
- Q7: What should the hub do when Search ends the route because of a zone (especially a zone placed on top of the drone)? (Team?)
- Q8: Can there be more than one cube of the same color? Search currently assumes one per color. (Marta?)