# Mission settings (SYS-16)

Everything that changes from one mission to the next lives in a settings file, so **nothing in the code changes on competition day**.

| File | Use |
|---|---|
| `standard.json` | The Rules values: 15 × 15 yd field, start corner SW, 5 ft start zone, 7 minutes |
| `changed.json` | Demo: NE start, 11 × 12 m field, 3 minutes |

## Change a setting

Edit the file, or override one setting on the command line (the command line wins):

```bash
python demo/nlp_claw_mission_demo.py --config config/standard.json --start-corner NE --time-limit 300
```

| Setting | Meaning |
|---|---|
| `field_width_m`, `field_length_m` | Field size in meters (width runs west-east, length south-north) |
| `start_corner` | `SW`, `SE`, `NE`, or `NW`: where the judges put the start zone |
| `start_zone_m` | Side of the start zone square (5 ft = 1.524 m) |
| `time_limit_s` | Mission time limit, seconds |
| `target_color` | `null` (the leader says it) or `red` / `blue` / `yellow` / `black` |
| `cruise_altitude_m`, `centering_altitude_m` | Flying heights. PLACEHOLDER |
| `lane_spacing_m`, `wall_margin_m` | Search's lane spacing and distance from the walls. PLACEHOLDER |
| `drone_width_m` | Propeller tip to tip, for "fully inside the start zone" (SYS-13). PLACEHOLDER: ask ECE |

Mistakes (a typo in a name, an unknown corner, a start zone bigger than the field) stop the launch with a clear message instead of flying with a bad value.

The drone always lands at the **center of the start zone**, calculated from these settings. Code: `command_center/mission_config.py`.
