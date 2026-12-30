"""The mission display, drawn off-screen (no window, no ffmpeg needed)."""

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import pytest

from command_center.hub import State
from main import Mission, MissionLog, main, make_parser, run_fast
from sim.view import MissionView, describe, shorten


def build(*options):
    args = make_parser().parse_args(["--fast", "--no-model", *options])
    return Mission(args, log=MissionLog(echo=False), background_voice=False)


def all_text(view):
    """Every piece of text drawn on the figure, joined (what a viewer would read)."""
    pieces = []
    for axes in view.figure.axes:
        pieces.append(axes.get_title(loc="left"))
        pieces.extend(text.get_text() for text in axes.texts)
    return "\n".join(pieces)


def fly_and_draw(*options, stop_at=None):
    """Fly a scripted mission, drawing every tick like the video does."""
    mission = build(*options)
    view = MissionView(plt, mission)

    last = [0.0]

    def frame(mission, now):
        view.track()
        stopping = stop_at is not None and stop_at(mission)
        if stopping or now - last[0] >= 5.0:       # a picture every 5 s, like a slow video
            last[0] = now
            view.draw(now)
        if stopping:
            return False

    try:
        end = run_fast(mission, on_tick=frame)
    finally:
        mission.close()
    view.draw(end)                                   # the final picture
    return mission, view


def teardown_function():
    plt.close("all")


def test_whole_mission_draws_and_ends_on_the_landing_verdict():
    mission, view = fly_and_draw()
    text = all_text(view)
    assert mission.hub.state == State.FINISH
    assert "Finish" in text
    assert "inside start zone" in text
    assert "Zoomed to the start zone" in text
    assert "NFC message: DELIVER TO START" in text
    assert "claw CLOSED" in text


def test_leader_lines_show_what_was_heard():
    mission, view = fly_and_draw()
    text = all_text(view)
    assert "black one is the target now" in text
    assert "retrieve black" in text
    assert "avoid NE" in text


def test_search_view_shows_the_whole_field_and_the_route():
    mission, view = fly_and_draw(stop_at=lambda m: m.hub.state == State.SEARCH
                                 and m.search.next_waypoint_index > 1)
    text = all_text(view)
    assert "Search" in text
    assert "from above" in text
    assert len(view.field_axes.lines) >= 2          # the planned route + the trail


def test_legend_follows_the_options():
    mission = build()
    view = MissionView(plt, mission)
    legend = "\n".join(view.legend_lines())
    assert "scripted leader" in legend
    assert "Claw: simulated board" in legend
    assert "NFC: simulated reader" in legend
    assert "model off" in legend
    mission.close()


def test_camera_says_so_before_any_cube_is_seen():
    mission = build()
    view = MissionView(plt, mission)
    view.draw(0.0)
    assert "no cube in view yet" in all_text(view)
    mission.close()


def test_camera_shows_the_real_photo_and_box_with_the_model(tmp_path):
    pytest.importorskip("ultralytics")
    from sim.photo_camera import load_cube_model
    if load_cube_model(log=lambda line: None) is None:
        pytest.skip("best.pt not found")
    args = make_parser().parse_args(["--fast"])
    mission = Mission(args, log=MissionLog(echo=False), background_voice=False)
    view = MissionView(plt, mission)

    def frame(mission, now):
        if mission.world.camera_view.last_look is not None:
            view.draw(now)
            return False

    try:
        run_fast(mission, on_tick=frame)
    finally:
        mission.close()
    assert view.camera_axes.images                  # the photo is on screen
    assert view.camera_axes.patches                 # with YOLO's box
    assert view.camera_axes.get_title(loc="left").startswith("YOLO: ")


def test_stills_are_saved(tmp_path):
    prefix = str(tmp_path / "frames" / "shot")
    assert main(["--no-model", "--stills", prefix, "--still-times", "10"]) == 0
    assert (tmp_path / "frames" / "shot_010.0.png").exists()
    assert (tmp_path / "frames" / "shot_final.png").exists()


def test_display_options_need_the_scripted_leader(capsys):
    assert main(["--voice", "keyboard", "--record", "x.mp4", "--no-model"]) == 2
    assert "only work with the scripted leader" in capsys.readouterr().out


def test_shorten_and_describe():
    assert shorten("abcdef", 10) == "abcdef"
    assert shorten("abcdefghijkl", 8) == "abcde..."

    class Heard:
        commands = [{"cmd": "abort", "stealth": True}]
        source = "i2c"
        latency_s = 0.0
    assert describe(Heard()) == "i2c 0.00 s: abort (stealth)"


def test_camera_coverage_is_one_band_as_wide_as_the_camera_view():
    mission, view = fly_and_draw(stop_at=lambda m: m.hub.state == State.SEARCH
                                 and m.search.next_waypoint_index > 1)
    ax = view.field_axes
    bands = [line for line in ax.lines if line.get_label() == "camera coverage"]
    assert len(bands) == 1
    assert len(bands[0].get_xdata()) == len(view.trail_x)       # every look, no gaps
    view.figure.canvas.draw()                                   # the scale that's really shown
    pixels_per_meter = ax.transData.transform((1, 0))[0] - ax.transData.transform((0, 0))[0]
    width_m = bands[0].get_linewidth() * view.figure.dpi / 72.0 / pixels_per_meter
    assert abs(width_m - 2 * mission.world.camera_view.view_radius) < 0.02
