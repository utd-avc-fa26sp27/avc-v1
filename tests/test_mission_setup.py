"""Search and the voice adapter are built from the same mission config."""

import pytest

from command_center.mission_config import MissionConfig
from command_center.mission_setup import build_search, build_voice
from nlp.llm_intent import Interpretation


def test_standard_search_covers_15_by_15_yards():
    search = build_search(MissionConfig())
    assert (search.field_width, search.field_length) == pytest.approx((13.716, 13.716))


def test_search_uses_the_configs_altitude_and_spacing():
    search = build_search(MissionConfig(cruise_altitude_m=1.6, lane_spacing_m=1.5))
    assert search.altitude == pytest.approx(1.6)
    assert search.spacing == pytest.approx(1.5)


def test_search_is_sized_in_the_field_frame_of_the_start_corner():
    """Start SE: the field frame's x runs north, so Search's width is the length."""
    search = build_search(MissionConfig(field_width_m=12, field_length_m=14, start_corner="SE"))
    assert (search.field_width, search.field_length) == pytest.approx((14.0, 12.0))


def test_spoken_avoid_zone_lands_inside_searchs_field():
    """A zone from the voice adapter fits the field Search flies, for every corner."""
    for corner in ("SW", "SE", "NE", "NW"):
        config = MissionConfig(field_width_m=12, field_length_m=14, start_corner=corner)
        search = build_search(config)

        def avoid_ne(text):
            return Interpretation(text, [{"cmd": "avoid_region", "region": "NE"}], "llm", 0.0)

        voice = build_voice(config, interpreter=avoid_ne, log=lambda line: None, background=False)
        voice.hear("avoid the northeast quarter")
        voice.understand_waiting()
        (command,) = voice.get_commands(0.0)
        (zone,) = command["zones"]
        x0, y0, x1, y1 = zone
        assert 0 <= x0 < x1 <= search.field_width + 1e-9, corner
        assert 0 <= y0 < y1 <= search.field_length + 1e-9, corner
        search.set_avoid(command["zones"])   # Search accepts it
