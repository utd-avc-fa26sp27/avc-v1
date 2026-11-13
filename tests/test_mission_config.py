"""Mission settings: defaults, file, command line, and mistakes caught (SYS-16)."""

import argparse
import json

import pytest

from command_center.mission_config import (MissionConfig, add_config_options, config_from_options,
                                           home_position, load_config, save_config, search_size,
                                           start_zone_margin,
                                           to_field_config)


def options(*words):
    parser = argparse.ArgumentParser()
    add_config_options(parser)
    return parser.parse_args(list(words))


def write_json(tmp_path, values):
    path = tmp_path / "mission.json"
    path.write_text(json.dumps(values))
    return str(path)


# -- where values come from --------------------------------------------------------


def test_defaults_are_the_rules_values():
    config = load_config()
    assert config.field_width_m == pytest.approx(13.716)     # 15 yd
    assert config.field_length_m == pytest.approx(13.716)
    assert config.start_corner == "SW"
    assert config.start_zone_m == pytest.approx(1.524)       # 5 ft
    assert config.time_limit_s == 420                        # 7 min
    assert config.target_color is None                       # the leader says it


def test_the_file_overrides_the_defaults(tmp_path):
    path = write_json(tmp_path, {"start_corner": "NE", "time_limit_s": 180})
    config = load_config(path)
    assert config.start_corner == "NE"
    assert config.time_limit_s == 180
    assert config.field_width_m == pytest.approx(13.716)     # not in the file: default


def test_command_line_overrides_the_file(tmp_path):
    path = write_json(tmp_path, {"start_corner": "NE", "time_limit_s": 180})
    config = config_from_options(options("--config", path, "--start-corner", "SE",
                                         "--field", "10x12", "--target", "red"))
    assert config.start_corner == "SE"                        # flag wins
    assert config.time_limit_s == 180                         # file kept
    assert (config.field_width_m, config.field_length_m) == (10.0, 12.0)
    assert config.target_color == "red"


def test_no_options_gives_the_defaults():
    assert config_from_options(options()) == MissionConfig()


def test_saved_config_loads_back_the_same(tmp_path):
    config = MissionConfig(start_corner="NW", time_limit_s=300)
    path = str(tmp_path / "saved.json")
    save_config(config, path)
    assert load_config(path) == config


def test_shipped_config_files_are_valid():
    standard = load_config("config/standard.json")
    assert standard == MissionConfig()                       # standard = the Rules values
    changed = load_config("config/changed.json")
    assert changed != standard


# -- what's calculated from the config ----------------------------------------------


def test_home_is_the_center_of_the_start_zone_for_every_corner():
    for corner in ("SW", "SE", "NE", "NW"):
        config = MissionConfig(start_corner=corner)
        assert home_position(config) == pytest.approx((0.762, 0.762)), corner


def test_search_size_swaps_for_a_rectangular_field_started_from_se():
    config = MissionConfig(field_width_m=10, field_length_m=12, start_corner="SE")
    assert search_size(config) == pytest.approx((12, 10))


def test_field_config_for_the_nlp_code_matches():
    config = MissionConfig(field_width_m=10, field_length_m=12, start_corner="NW")
    field = to_field_config(config)
    assert (field.width_m, field.length_m, field.start_corner) == (10, 12, "NW")
    assert field.start_zone_m == pytest.approx(config.start_zone_m)


# -- mistakes caught at launch, with a clear message ---------------------------------


@pytest.mark.parametrize("changes, message", [
    ({"start_corner": "north"}, "start_corner"),
    ({"time_limit_s": 0}, "time_limit_s"),
    ({"field_width_m": -5}, "field_width_m"),
    ({"start_zone_m": 20}, "bigger than the field"),
    ({"drone_width_m": 2.0}, "can never fit"),
    ({"centering_altitude_m": 3.0}, "centering_altitude_m"),
    ({"target_color": "green"}, "target_color"),
])
def test_bad_values_are_rejected(tmp_path, changes, message):
    path = write_json(tmp_path, changes)
    with pytest.raises(ValueError, match=message):
        load_config(path)


def test_a_misspelled_setting_is_rejected(tmp_path):
    path = write_json(tmp_path, {"time_limt_s": 180})
    with pytest.raises(ValueError, match="Unknown setting"):
        load_config(path)


# -- fully inside the start zone (SYS-13) ----------------------------------------------


def test_drone_at_the_center_has_room_to_spare():
    config = MissionConfig()                       # 1.524 m zone, 0.6 m drone
    assert start_zone_margin(config, 0.762, 0.762) == pytest.approx(0.462)


def test_drone_touching_the_line_has_zero_margin():
    config = MissionConfig()
    assert start_zone_margin(config, 0.3, 0.762) == pytest.approx(0.0)


def test_drone_sticking_out_has_negative_margin():
    config = MissionConfig()
    assert start_zone_margin(config, 1.4, 0.762) == pytest.approx(-0.176)


def test_center_inside_but_propellers_out_is_not_inside():
    """The Rules' picture: arriving isn't enough, the whole vehicle must be in."""
    config = MissionConfig()
    assert start_zone_margin(config, 1.4, 1.4) < 0     # center is inside the zone
