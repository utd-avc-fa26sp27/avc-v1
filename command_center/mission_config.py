"""Mission settings in one place (requirement SYS-16: field size, start/end
location, time limit, and target configurable in software).

Analogy: the settings page of an app. The code never changes on competition
day; only this page does.

Where the values come from, later ones winning:
    1. The defaults below (the Rules values)
    2. A JSON file, e.g. config/standard.json            --config FILE
    3. Command-line flags                                 --start-corner NE, ...

    parser = argparse.ArgumentParser()
    add_config_options(parser)
    config = config_from_options(parser.parse_args())

Field frame reminder: the origin is the start corner, so the start zone is
always the square from (0, 0) to (start_zone_m, start_zone_m), whichever
corner the judges pick. Home (where the drone lands at the end) is its
center.
"""

from __future__ import annotations

import json
from dataclasses import asdict, dataclass, fields

from command_center.types import CubeColor
from nlp.field_geometry import field_dims
from nlp.intent import CORNERS, FieldConfig


@dataclass
class MissionConfig:
    # The field (compass sizes: width runs west-east, length south-north)
    field_width_m: float = 13.716            # 15 yd (Rules)
    field_length_m: float = 13.716
    start_corner: str = "SW"                 # the judges pick it on the day
    start_zone_m: float = 1.524              # 5 ft square (Rules 2.8)

    # The mission
    time_limit_s: float = 420                # 7 minutes (Rules 2.3-2.5)
    target_color: str | None = None          # usually the leader says it; set to start without

    # Flying and searching
    cruise_altitude_m: float = 1.3           # PLACEHOLDER (Search contract Q4)
    centering_altitude_m: float = 1.0        # PLACEHOLDER
    lane_spacing_m: float = 2.0              # PLACEHOLDER: a bit less than the camera's view width
    wall_margin_m: float = 1.0               # PLACEHOLDER

    # The drone
    drone_width_m: float = 0.6               # PLACEHOLDER: propeller tip to tip (ask ECE)


def home_position(config):
    """Center of the start zone, in the field frame. Where the drone lands at the end."""
    half = config.start_zone_m / 2
    return (half, half)


def start_zone_margin(config, x, y):
    """How far the drone's footprint is inside the start zone, in meters (SYS-13).

    The drone counts as a square drone_width_m wide, centered at (x, y).
    Positive = fully inside, with that much to spare on the tightest side.
    Negative = sticking out by that much.
    """
    half_drone = config.drone_width_m / 2
    zone = config.start_zone_m
    left_gap = x - half_drone
    right_gap = zone - (x + half_drone)
    bottom_gap = y - half_drone
    top_gap = zone - (y + half_drone)
    return min(left_gap, right_gap, bottom_gap, top_gap)


def to_field_config(config):
    """The FieldConfig that Ani's NLP code (voice adapter, field_geometry) uses."""
    return FieldConfig(width_m=config.field_width_m, length_m=config.field_length_m,
                       start_corner=config.start_corner, start_zone_m=config.start_zone_m)


def search_size(config):
    """(width, length) of the field along the field frame's x and y, for Search."""
    return field_dims(to_field_config(config))


def check_config(config):
    """Catch typos and impossible values at launch, with a clear message."""
    problems = []
    if config.start_corner not in CORNERS:
        problems.append("start_corner must be one of " + ", ".join(CORNERS)
                        + ", not " + repr(config.start_corner))
    for name in ("field_width_m", "field_length_m", "start_zone_m", "time_limit_s",
                 "cruise_altitude_m", "centering_altitude_m", "lane_spacing_m", "drone_width_m"):
        if not getattr(config, name) > 0:
            problems.append(name + " must be more than 0")
    if config.wall_margin_m < 0:
        problems.append("wall_margin_m can't be negative")
    if config.start_zone_m > min(config.field_width_m, config.field_length_m):
        problems.append("start_zone_m is bigger than the field")
    if config.drone_width_m >= config.start_zone_m:
        problems.append("drone_width_m must be smaller than start_zone_m, or it can never fit inside")
    if config.centering_altitude_m > config.cruise_altitude_m:
        problems.append("centering_altitude_m should not be above cruise_altitude_m")
    if config.target_color is not None:
        known = [color.value for color in CubeColor]
        if config.target_color not in known:
            problems.append("target_color must be one of " + ", ".join(known) + " or null, not "
                            + repr(config.target_color))
    if problems:
        raise ValueError("Mission config problems:\n  - " + "\n  - ".join(problems))


def load_config(path=None, overrides=None):
    """Defaults, then the JSON file (if any), then overrides (a dict). Checked."""
    values = asdict(MissionConfig())
    if path:
        with open(path) as file:
            from_file = json.load(file)
        unknown = []
        for name in from_file:
            if name not in values:
                unknown.append(name)
        if unknown:
            raise ValueError("Unknown setting(s) in " + str(path) + ": " + ", ".join(unknown)
                             + ". Known: " + ", ".join(values))
        values.update(from_file)
    if overrides:
        for name in overrides:
            if overrides[name] is not None:
                values[name] = overrides[name]
    config = MissionConfig(**values)
    check_config(config)
    return config


def save_config(config, path):
    """Write a config to JSON (e.g. to start a new competition-day file)."""
    with open(path, "w") as file:
        json.dump(asdict(config), file, indent=2)
        file.write("\n")


# -- command line -----------------------------------------------------------------


def add_config_options(parser):
    parser.add_argument("--config", default=None,
                        help="mission settings file (JSON), e.g. config/standard.json")
    parser.add_argument("--field", default=None,
                        help="field size in meters, WIDTHxLENGTH (west-east x south-north)")
    parser.add_argument("--start-corner", choices=CORNERS, default=None,
                        help="corner the judges put the start zone in")
    parser.add_argument("--time-limit", type=float, default=None, help="mission time limit, seconds")
    parser.add_argument("--target", default=None, help="target color to start with (optional)")


def config_from_options(args):
    overrides = {
        "start_corner": args.start_corner,
        "time_limit_s": args.time_limit,
        "target_color": args.target,
    }
    if args.field:
        width_text, _, length_text = args.field.lower().partition("x")
        overrides["field_width_m"] = float(width_text)
        overrides["field_length_m"] = float(length_text)
    return load_config(args.config, overrides)


def describe(config):
    """One line per setting, for the start of the mission log."""
    lines = []
    for setting in fields(config):
        lines.append("  " + setting.name + " = " + str(getattr(config, setting.name)))
    return "\n".join(lines)
