"""Search and the voice adapter are built from the same field config."""

import argparse

import pytest

from command_center.mission_setup import (add_field_options, build_search, build_voice,
                                          field_from_options)
from nlp.llm_intent import Interpretation


def options(*words):
    parser = argparse.ArgumentParser()
    add_field_options(parser)
    return parser.parse_args(list(words))


def test_default_field_is_15_by_15_yards_from_the_sw_corner():
    field = field_from_options(options())
    assert field.width_m == pytest.approx(13.716)
    assert field.length_m == pytest.approx(13.716)
    assert field.start_corner == "SW"


def test_search_is_sized_in_the_field_frame_of_the_start_corner():
    """Start SE: the field frame's x runs north, so Search's width is the length."""
    field = field_from_options(options("--field", "12x14", "--start-corner", "SE"))
    search = build_search(field)
    assert (search.field_width, search.field_length) == pytest.approx((14.0, 12.0))


def test_spoken_avoid_zone_lands_inside_searchs_field():
    """A zone from the voice adapter fits the field Search flies, for every corner."""
    for corner in ("SW", "SE", "NE", "NW"):
        field = field_from_options(options("--field", "12x14", "--start-corner", corner))
        search = build_search(field)

        def avoid_ne(text):
            return Interpretation(text, [{"cmd": "avoid_region", "region": "NE"}], "llm", 0.0)

        voice = build_voice(field, interpreter=avoid_ne, log=lambda line: None, background=False)
        voice.hear("avoid the northeast quarter")
        voice.understand_waiting()
        (command,) = voice.get_commands(0.0)
        (zone,) = command["zones"]
        x0, y0, x1, y1 = zone
        assert 0 <= x0 < x1 <= search.field_width + 1e-9, corner
        assert 0 <= y0 < y1 <= search.field_length + 1e-9, corner
        search.set_avoid(command["zones"])   # Search accepts it
