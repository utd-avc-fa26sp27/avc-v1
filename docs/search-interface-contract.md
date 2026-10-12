# Search Contract (v0.2 draft)

Owner: James. Pattern: **snake** (agreed). In-process Python on the Jetson. Pure computation: no I/O, no MAVLink, no sleeps.

## Frame
Meters, radians. Field frame: origin at the start-zone corner, x and y along the walls, z up, yaw 0 = +x (counter-clockwise positive).
Field defaults to 13.716 m square (15 yd), configurable. The flight wrapper converts to NED, not Search.

## API
```python
p = SnakePlanner(field_w, field_l, altitude, spacing, margin)   # spacing/altitude TBD
p.set_target(color | None)        # any time, takes effect next update
p.set_avoid(rects)                # list of (x0, y0, x1, y1), field frame
r = p.update(pose, detections, now)

Pose(x, y, z, yaw, valid, timestamp)
Detection(color, x, y, z, confidence, timestamp)     # field frame
SearchResult(status, waypoint, target_pos, progress, events)
```
`color` is `red | blue | yellow | black`. `waypoint` and `target_pos` are `(x, y, z)` or `None`. `progress` is 0 to 1.

| `status` | Hub does |
|---|---|
| `SEARCHING` | Fly to `waypoint` |
| `TARGET_LOCATED` | Leave search, approach `target_pos` |
| `COVERAGE_COMPLETE` | Hub decides (second pass or abort) |
| `HOLD` | Hover. Pose is invalid or older than 0.5 s |

## Rules
1. Snake: long legs along x, step `spacing` in y between legs, alternate direction. Advance when within 0.3 m of the waypoint.
2. Waypoints stay inside the field minus `margin` and outside avoid rects.
3. Confirm a target after 3 consecutive detections of its color (confidence 0.6 or higher, within 0.3 m of each other).
4. Remember every cube seen. `set_target()` on an already-seen color returns `TARGET_LOCATED` on the next update.
5. Deterministic and idempotent for identical inputs.
6. `events` for the Appendix B log: `SEARCH_STARTED`, `CUBE_SEEN`, `TARGET_CHANGED`, `TARGET_LOCATED` (each with color, x, y, elapsed time).

Called at about 10 Hz by the hub. Must finish in under 20 ms.

## Example
In: `{"now": 12.4, "pose": {"x": 3.2, "y": 1.1, "z": 1.3, "yaw": 0, "valid": true, "timestamp": 12.35}, "detections": [{"color": "yellow", "x": 6.4, "y": 2.0, "z": 0.08, "confidence": 0.93, "timestamp": 12.3}]}`
Out: `{"status": "SEARCHING", "waypoint": [4.2, 1.1, 1.3], "target_pos": null, "progress": 0.18, "events": [{"name": "CUBE_SEEN", "color": "yellow", "x": 6.4, "y": 2.0}]}`

## Done when
Sim covers the full field with no gaps. A stale pose returns `HOLD` within one cycle. No waypoint is ever out of bounds or inside an avoid rect. A mock can be written from this page alone.

## Open questions
- Q1: Rover location. The abstract says "objective area", the solution text says "starting area". I assume the start zone, so origin = start-zone corner. (Jonathan, Marta)
- Q2: Who converts detections from camera frame to field frame? (Naomi)
- Q3: Who owns obstacle-avoiding routing to a located cube? (Team)
- Q4: Altitude and `spacing` come from the camera footprint minus about 20% overlap. (Aiden, Naomi)
- Q5: How do "southwest quarter" style phrases map to field axes? (Marta)

Reviewers: Naomi (detections, pose), Anirudh (target, avoid), Jonathan (field, origin).
