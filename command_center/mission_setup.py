"""Builds the mission's pieces from ONE MissionConfig.

Why: Search, the voice adapter and the hub all need the field size and
start corner. If each had its own numbers, spoken avoid zones or the trip
home could land in the wrong place. Build them all here, from the same
config (requirement SYS-16).

    parser = argparse.ArgumentParser()
    add_config_options(parser)               # from mission_config
    config = config_from_options(parser.parse_args())
    search = build_search(config)
    voice = build_voice(config)
    hub = Hub(Modules(search=search, voice=voice, ...), config)

The field frame always starts at the start corner (nlp/field_geometry.py),
so the start zone is always next to (0, 0), whichever corner the judges pick.
"""

from __future__ import annotations

from command_center.adapters.voice_adapter import VoiceAdapter
from command_center.mission_config import search_size, to_field_config
from nlp.llm_intent import DEFAULT_URL
from search.snake_planner import SnakePlanner


def build_search(config):
    """SnakePlanner sized for this field, in the field frame of its start corner."""
    width, length = search_size(config)
    return SnakePlanner(width, length, config.cruise_altitude_m, config.lane_spacing_m,
                        config.wall_margin_m)


def build_voice(config, interpreter=None, llm_url=DEFAULT_URL, log=print, background=True):
    """Voice adapter that shares Search's field."""
    return VoiceAdapter(field=to_field_config(config), interpreter=interpreter, llm_url=llm_url,
                        log=log, background=background)
