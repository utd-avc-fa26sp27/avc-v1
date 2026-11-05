"""Builds the mission's field-dependent pieces from ONE field config.

Why: Search and the voice adapter both need the field size and start
corner. If each had its own numbers, spoken avoid zones could land in the
wrong place. Build both here, from the same FieldConfig (requirement SYS-16:
field size and start location configurable in software).

    parser = argparse.ArgumentParser()
    add_field_options(parser)
    args = parser.parse_args()
    field = field_from_options(args)
    search = build_search(field)
    voice = build_voice(field)

The field frame always starts at the start corner (nlp/field_geometry.py),
so the hub's HOME_POSITION near (0, 0) is right for any corner.
"""

from __future__ import annotations

from command_center.adapters.voice_adapter import VoiceAdapter
from command_center.hub import CRUISE_ALTITUDE
from nlp.field_geometry import field_dims
from nlp.intent import CORNERS, YD, FieldConfig
from nlp.llm_intent import DEFAULT_URL
from search.snake_planner import SnakePlanner

SEARCH_SPACING = 2.0   # meters between legs. PLACEHOLDER (camera footprint, Search contract Q4)
SEARCH_MARGIN = 1.0    # meters from the walls. PLACEHOLDER

DEFAULT_FIELD_M = 15 * YD   # 15 x 15 yd (Rules)


def add_field_options(parser):
    """Adds --field WIDTHxLENGTH (meters, west-east x south-north) and --start-corner."""
    parser.add_argument("--field", default="%.3fx%.3f" % (DEFAULT_FIELD_M, DEFAULT_FIELD_M),
                        help="field size in meters, WIDTHxLENGTH (west-east x south-north)")
    parser.add_argument("--start-corner", choices=CORNERS, default="SW",
                        help="corner the judges put the start zone in")


def field_from_options(args):
    width_text, _, length_text = args.field.lower().partition("x")
    return FieldConfig(width_m=float(width_text), length_m=float(length_text),
                       start_corner=args.start_corner)


def build_search(field):
    """SnakePlanner sized for this field, in the field frame of its start corner."""
    width, length = field_dims(field)
    return SnakePlanner(width, length, CRUISE_ALTITUDE, SEARCH_SPACING, SEARCH_MARGIN)


def build_voice(field, interpreter=None, llm_url=DEFAULT_URL, log=print, background=True):
    """Voice adapter that shares Search's field config."""
    return VoiceAdapter(field=field, interpreter=interpreter, llm_url=llm_url, log=log,
                        background=background)
