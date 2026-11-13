"""Mission demo: the leader speaks, the hub flies a simulated mission.

What's real and what's simulated:
    Command center hub + mission_setup ...... real
    Search (snake planner) .................. real
    Leader's Intent / NLP (Ani) ............. real (regex parser; --llm for the model)
    Claw adapter + packet.py ................ real, talking to a simulated ESP32
                                              (or the real one with --claw-port)
    Flight + position, camera, NFC .......... simulated (fakes.py)

Run from the repo root:

    python demo/nlp_claw_mission_demo.py                    # scripted leader, live window
    python demo/nlp_claw_mission_demo.py --type             # YOU type the leader's sentences
    python demo/nlp_claw_mission_demo.py --record demo/mission.mp4   # backup video, no waiting
    python demo/nlp_claw_mission_demo.py --stills demo/frame         # a few PNGs (checking the look)

Mission settings (SYS-16), same options as the real launcher:
    --config config/changed.json  a settings file (default: the Rules values)
    --start-corner NE  --field 11x12  --time-limit 180  --target red

Autopilot coordinates (what Hudson's movement.py would be sent):
    --takeoff-heading 30          compass direction the field's +x wall points, degrees
                                  (the autopilot's yaw at takeoff; default 0 = north)

Optional hardware and software (all off by default):
    --claw-port /dev/ttyUSB0      the real claw's ESP32
    --llm                         Ani's local model at http://127.0.0.1:8081 (llama-server)

Sentences to try with --type:
    Retrieve the red box and bring it back to the starting zone.
    turn on
    Avoid the northeast quarter of the field.
    Change of plans, the black one is the target now.
    Abort the mission, remain undetected.

Needs: matplotlib, pyserial; ffmpeg for --record.
"""

import argparse
import os
import sys
import time

# Let this script import the project's packages when run from the repo root.
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import math  # noqa: E402

from command_center.adapters.claw_adapter import ClawAdapter, load_packet_module  # noqa: E402
from command_center.field_frame import FieldFrame  # noqa: E402
from command_center.fakes import FakeCamera, FakeFlight, FakePayload  # noqa: E402
from command_center.hub import Hub, Modules, State, run  # noqa: E402
from command_center.mission_config import (add_config_options, config_from_options,  # noqa: E402
                                           home_position, search_size, to_field_config)
from command_center.mission_setup import build_search, build_voice  # noqa: E402
from command_center.types import CubeColor  # noqa: E402
from nlp.field_geometry import start_zone_rect  # noqa: E402
from nlp.languageInstructions import regex_only  # noqa: E402

# The quarter diagonally across from the start corner, in compass words.
# Avoiding it never covers the start zone, whichever corner the judges pick.
OPPOSITE_QUARTER = {"SW": "northeast", "NE": "southwest", "SE": "northwest", "NW": "southeast"}


def make_script(config):
    """The leader's sentences in the scripted run: (seconds after launch, sentence)."""
    return [
        (0.5, "Retrieve the red box and bring it back to the starting zone."),
        (1.0, "Avoid the " + OPPOSITE_QUARTER[config.start_corner] + " quarter of the field."),
        (2.0, "turn on"),
        (38.0, "Change of plans, the black one is the target now."),
    ]


# Cubes on the floor: (color, fraction of the way along x, fraction along y),
# so they stay inside the field whatever size the config gives it.
CUBE_SPOTS = [
    (CubeColor.RED, 0.22, 0.79),
    (CubeColor.BLACK, 0.77, 0.23),
    (CubeColor.YELLOW, 0.79, 0.79),
    (CubeColor.BLUE, 0.44, 0.50),
]


def place_cubes(config):
    """Cubes as (color, x, y) in field meters for this config's field."""
    width, length = search_size(config)
    cubes = []
    for color, along_x, along_y in CUBE_SPOTS:
        cubes.append((color, round(along_x * width, 2), round(along_y * length, 2)))
    return cubes

# Colors (one job each)
BG = "#f8f8f6"
INK = "#222222"
MUTED = "#666666"
PATH_COLOR = "#2a78d6"
ROUTE_COLOR = "#9bbbe6"
COVERAGE_COLOR = "#dbe8f9"
AVOID_COLOR = "#d03b3b"
CUBE_DRAW = {CubeColor.RED: "#d03b3b", CubeColor.BLUE: "#1c5cab",
             CubeColor.YELLOW: "#eda100", CubeColor.BLACK: "#111111"}
CLAW_COLORS = {"OPEN": "#1baf7a", "CLOSED": "#d03b3b", "MOVING": "#eda100",
               "FAULT": "#7a2e10", "UNKNOWN": "#999999"}

STATE_LABELS = {
    State.STANDBY: "Standby", State.TAKEOFF: "Takeoff", State.SEARCH: "Search",
    State.CENTER_ON_CUBE: "Center on cube", State.LAND: "Land", State.PICKUP: "Pickup",
    State.READ_NFC: "Read NFC", State.RETURN: "Return",
    State.CENTER_ON_START: "Center on start", State.FINISH: "Finish",
    State.EMERGENCY_LAND: "Emergency land",
}


# ----------------------------------------------------------------------
# The simulated ESP32 (the claw adapter and packet.py stay real)
# ----------------------------------------------------------------------


class SimulatedEsp32:
    """Pretends to be the USB serial link to the claw's ESP32.

    Speaks Sriram's packet format through the real packet.py: reads the
    adapter's "open"/"close" packets and answers "claw_opened"/"claw_closed",
    like the firmware does.
    """

    REPLIES = {"open": "claw_opened", "close": "claw_closed"}

    def __init__(self):
        self.packet = load_packet_module()
        self.parser = self.packet.PacketParser()
        self.incoming = b""            # bytes waiting for the adapter to read
        self.commands_received = []    # for the display

    def write(self, data):
        self.parser.feed(data)
        packet = self.parser.nextPacket()
        while packet is not None:
            command = packet.getPayloadString()
            self.commands_received.append(command)
            reply = self.REPLIES.get(command, "invalid_command")
            self.incoming = self.incoming + self.packet.Packet.fromString(reply).toBytes()
            packet = self.parser.nextPacket()

    @property
    def in_waiting(self):
        return len(self.incoming)

    def read(self, count):
        data = self.incoming[:count]
        self.incoming = self.incoming[count:]
        return data

    def close(self):
        pass


def make_claw(port):
    """(claw adapter, simulated ESP32 or None, label for the screen)."""
    if port:
        print("Opening the real claw on " + port + " (the ESP32 reboots; ~2 s) ...")
        return ClawAdapter.open(port), None, "real ESP32 on " + port
    esp32 = SimulatedEsp32()
    return ClawAdapter(esp32), esp32, "real adapter -> simulated ESP32"


# ----------------------------------------------------------------------
# Building the mission
# ----------------------------------------------------------------------


class Logbook:
    """Collects log lines; optionally prints them, highlighting state changes."""

    def __init__(self, echo=True):
        self.lines = []
        self.echo = echo
        self.use_color = echo and sys.stdout.isatty()

    def __call__(self, line):
        self.lines.append(line)
        if not self.echo:
            return
        if " -> " in line and self.use_color and line.startswith("["):
            print("\033[1;34m" + line + "\033[0m")      # bold blue: state change
        elif line.startswith("voice") and self.use_color:
            print("\033[35m" + line + "\033[0m")        # purple: the leader
        else:
            print(line)


class Demo:
    """Everything one demo run needs, built from the command-line options."""

    def __init__(self, args, echo, background_voice):
        self.config = config_from_options(args)
        self.config_label = os.path.basename(args.config) if args.config else "default settings"
        self.field = to_field_config(self.config)     # for drawing the start zone
        self.cubes = place_cubes(self.config)
        home = home_position(self.config)
        self.frame = FieldFrame(home[0], home[1], math.radians(args.takeoff_heading))
        self.flight = FakeFlight(speed=args.speed)
        self.claw, self.esp32, self.claw_label = make_claw(args.claw_port)
        self.hub_log = Logbook(echo)
        self.voice_log = Logbook(echo)

        interpreter = None if args.llm else regex_only
        self.voice = build_voice(self.config, interpreter=interpreter,
                                 llm_url=args.llm or "http://127.0.0.1:8081",
                                 log=self.voice_log, background=background_voice)
        self.voice_label = "local model (" + args.llm + ")" if args.llm else "regex parser"

        self.search = build_search(self.config)
        self.hub = Hub(Modules(
            search=self.search,
            pose_source=self.flight,
            camera=FakeCamera(self.flight, self.cubes, home=home_position(self.config)),
            voice=self.voice,
            flight=self.flight,
            claw=self.claw,
            payload=FakePayload(message="CUBE ID 7"),
        ), self.config, log=self.hub_log)

        self.script = [] if args.type else make_script(self.config)
        self.next_line = 0

    def say_scripted_lines(self, seconds_since_launch, interpret_now):
        """Hand the leader's scripted sentences to the voice adapter on time."""
        while self.next_line < len(self.script) and self.script[self.next_line][0] <= seconds_since_launch:
            self.voice.hear(self.script[self.next_line][1])
            self.next_line = self.next_line + 1
            if interpret_now:
                self.voice.understand_waiting()

    def close(self):
        self.voice.close()
        if self.esp32 is None:
            self.claw.close()


# ----------------------------------------------------------------------
# The picture
# ----------------------------------------------------------------------


class MissionView:
    """Field on the left; state, claw, leader, and hub log on the right."""

    def __init__(self, plt, demo):
        self.plt = plt
        self.demo = demo
        self.figure = plt.figure(figsize=(12.8, 7.2), dpi=100)   # 1280 x 720
        self.figure.patch.set_facecolor(BG)
        self.field_axes = self.figure.add_axes([0.02, 0.12, 0.50, 0.81])
        self.panel = self.figure.add_axes([0.55, 0.03, 0.44, 0.94])
        self.trail_x = []
        self.trail_y = []

    def draw(self, now):
        self.draw_field()
        self.draw_panel(now)

    def draw_field(self):
        from matplotlib.patches import Circle, Rectangle

        demo = self.demo
        hub = demo.hub
        flight = demo.flight
        search = demo.search
        width = search.field_width
        length = search.field_length
        self.trail_x.append(flight.x)
        self.trail_y.append(flight.y)

        # Final approach: zoom onto the start zone, drawn to true scale (SYS-13).
        zoomed = hub.heading_home and hub.state in (State.CENTER_ON_START, State.LAND, State.FINISH)
        ax = self.field_axes
        ax.clear()
        ax.set_facecolor(BG)
        if zoomed:
            view = demo.config.start_zone_m + 1.2
            ax.set_xlim(-0.6, view)
            ax.set_ylim(-0.6, view)
        else:
            ax.set_xlim(-0.5, width + 0.5)
            ax.set_ylim(-0.5, length + 0.5)
        ax.set_aspect("equal")
        ax.set_xticks([])
        ax.set_yticks([])
        for spine in ax.spines.values():
            spine.set_visible(False)
        ax.add_patch(Rectangle((0, 0), width, length, fill=False, edgecolor="#444444", linewidth=2))

        x0, y0, x1, y1 = start_zone_rect(demo.field)
        ax.add_patch(Rectangle((x0, y0), x1 - x0, y1 - y0, facecolor="#e4f4ee",
                               edgecolor="#6fb39a", linewidth=1.2, zorder=2))
        ax.text((x0 + x1) / 2, (y0 + y1) / 2, "start", ha="center", va="center", fontsize=9,
                color="#24594a", zorder=2)

        # avoid zones (from the leader)
        for zone_x0, zone_y0, zone_x1, zone_y1 in search.avoid_zones:
            ax.add_patch(Rectangle((zone_x0, zone_y0), zone_x1 - zone_x0, zone_y1 - zone_y0,
                                   facecolor=AVOID_COLOR, alpha=0.10, edgecolor=AVOID_COLOR,
                                   hatch="//", linewidth=1.5, zorder=1))
            ax.text(zone_x0 + 0.2, zone_y1 - 0.2, "avoid", color=AVOID_COLOR, fontsize=10,
                    fontweight="bold", va="top", zorder=2)

        # camera coverage (clipped to the walls), planned route, flight trail
        walls = Rectangle((0, 0), width, length, transform=ax.transData)
        coverage_every = 4 if not zoomed else len(self.trail_x) + 1   # no shading when zoomed
        for i in range(0, len(self.trail_x), coverage_every):
            seen = Circle((self.trail_x[i], self.trail_y[i]), search.spacing / 2,
                          color=COVERAGE_COLOR, linewidth=0, zorder=1)
            ax.add_patch(seen)
            seen.set_clip_path(walls)
        if hub.state == State.SEARCH:
            remaining = search.waypoints[search.next_waypoint_index:]
            if remaining:
                route_x = [flight.x]                 # each waypoint is (leg, (x, y, z))
                route_y = [flight.y]
                for leg, point in remaining:
                    route_x.append(point[0])
                    route_y.append(point[1])
                ax.plot(route_x, route_y, color=ROUTE_COLOR, linewidth=1.2, linestyle="--",
                        zorder=2)
        ax.plot(self.trail_x, self.trail_y, color=PATH_COLOR, linewidth=2, zorder=3)

        # cubes: the target is outlined; Search's confirmed sightings get a tick
        cube_size = 0.1524 if zoomed else 0.5        # true size when zoomed
        for color, cube_x, cube_y in demo.cubes:
            carried = hub.cube_retrieved and color == hub.target_color
            if carried and flight.z < 0.05:
                cube_x, cube_y = flight.x, flight.y                # set down under the drone
            elif carried:
                drop = 0.3 if zoomed else 0.75
                cube_x, cube_y = flight.x, flight.y - drop
                ax.plot([flight.x, cube_x], [flight.y, cube_y + cube_size / 2], color=INK,
                        linewidth=1.5, zorder=4)
            is_target = color == hub.target_color
            ax.add_patch(Rectangle((cube_x - cube_size / 2, cube_y - cube_size / 2),
                                   cube_size, cube_size,
                                   facecolor=CUBE_DRAW[color],
                                   edgecolor=INK if is_target else "white",
                                   linewidth=2.5 if is_target else 1.5, zorder=4))
            if color in search.confirmed_cubes and not carried:
                ax.text(cube_x + 0.35, cube_y + 0.3, "seen", fontsize=8, color=MUTED, zorder=4)

        # near the end: the drone's real footprint, and the SYS-13 verdict
        if zoomed:
            half = demo.config.drone_width_m / 2
            ax.add_patch(Rectangle((flight.x - half, flight.y - half), 2 * half, 2 * half,
                                   fill=False, edgecolor=INK, linestyle="--", linewidth=1.2,
                                   zorder=5))
        if hub.landing_margin is not None:
            inside = hub.landing_margin >= 0
            verdict = ("inside start zone, %.2f m to spare" % hub.landing_margin if inside
                       else "OUTSIDE start zone by %.2f m" % -hub.landing_margin)
            ax.text(0.0, y1 + 0.15, ("\u2713 " if inside else "\u2717 ") + verdict,
                    fontsize=11, fontweight="bold", color="#1b8a5a" if inside else AVOID_COLOR,
                    va="bottom", zorder=7)

        # the drone (bigger when higher)
        size = 0.32 + 0.12 * max(flight.z, 0.0)
        if zoomed:                                     # true size: half the drone's width
            size = demo.config.drone_width_m / 2 * (0.8 + 0.2 * max(flight.z, 0.0))
        ax.add_patch(Circle((flight.x, flight.y), size, facecolor="none", edgecolor=INK,
                            linewidth=2.4, zorder=5))
        ax.add_patch(Circle((flight.x, flight.y), size * 0.35, color=INK, zorder=6))
        title = "Field %.1f x %.1f m from above, start corner %s  (%s)" % (
            width, length, demo.field.start_corner, demo.config_label)
        if zoomed:
            title = "Zoomed to the start zone (true scale): dashed square = drone, %.2f m wide" % (
                demo.config.drone_width_m)
        ax.set_title(title,
                     fontsize=12, color=INK, loc="left")
        ax.text(0.0, -0.03, "Drawn in the field frame: the start corner is always bottom-left.",
                transform=ax.transAxes, fontsize=9, color=MUTED, va="top")
        north, east, down = demo.frame.to_ned(flight.x, flight.y, flight.z)
        down = down + 0.0                              # show 0.00, not -0.00
        ax.text(0.0, -0.075, "Field x %5.2f  y %5.2f  z %4.2f m   ->   autopilot N %+6.2f  E %+6.2f  "
                "D %+5.2f m" % (flight.x, flight.y, flight.z, north, east, down),
                transform=ax.transAxes, fontsize=9.5, color=INK, va="top", family="monospace")

    def draw_panel(self, now):
        from matplotlib.patches import FancyBboxPatch

        demo = self.demo
        hub = demo.hub
        panel = self.panel
        panel.clear()
        panel.set_facecolor(BG)
        panel.set_xlim(0, 1)
        panel.set_ylim(0, 1)
        panel.axis("off")

        # state, time, target
        panel.text(0.0, 0.99, "Mission state", fontsize=11, color=MUTED, va="top")
        state_color = AVOID_COLOR if hub.state == State.EMERGENCY_LAND else PATH_COLOR
        panel.text(0.0, 0.955, STATE_LABELS[hub.state], fontsize=26, fontweight="bold",
                   color=state_color, va="top")
        elapsed = 0.0 if hub.mission_start_time is None else now - hub.mission_start_time
        target = "none yet" if hub.target_color is None else hub.target_color.value + " cube"
        panel.text(0.0, 0.865, "Time %.1f of %.0f s     Target: %s"
                   % (max(elapsed, 0.0), demo.config.time_limit_s, target),
                   fontsize=12, color=INK, va="top")

        # claw
        claw_state = demo.claw.get_state(now)
        panel.add_patch(FancyBboxPatch((0.0, 0.775), 0.22, 0.05, boxstyle="round,pad=0.008",
                                       facecolor=CLAW_COLORS.get(claw_state, "#999999"),
                                       edgecolor="none"))
        panel.text(0.11, 0.80, "claw " + claw_state, fontsize=11, fontweight="bold",
                   color="white", ha="center", va="center")
        claw_note = demo.claw_label
        if demo.esp32 is not None and demo.esp32.commands_received:
            claw_note = claw_note + "\nESP32 received: " + ", ".join(demo.esp32.commands_received[-4:])
        panel.text(0.25, 0.80, claw_note, fontsize=9.5, color=MUTED, va="center")

        # the leader
        panel.text(0.0, 0.73, "Leader (" + demo.voice_label + ")", fontsize=11, color=MUTED,
                   va="top")
        heard = demo.voice.heard[-4:]
        row = 0.69
        for interpretation in heard:
            panel.text(0.0, row, '"' + shorten(interpretation.text, 60) + '"', fontsize=10,
                       color=INK, va="top", style="italic")
            panel.text(0.03, row - 0.035, "-> " + describe(interpretation), fontsize=9.5,
                       color="#7a3a8c", va="top", family="monospace")
            row = row - 0.08

        # hub log
        # hub log: decisions only (the Leader section above already shows commands)
        panel.text(0.0, 0.36, "Hub log", fontsize=11, color=MUTED, va="top")
        decisions = []
        for line in demo.hub_log.lines:
            if "command: " not in line:
                decisions.append(line)
        recent = decisions[-6:]
        for i in range(len(recent)):
            line = recent[i]
            weight = "bold" if " -> " in line else "normal"
            panel.text(0.0, 0.32 - i * 0.037, shorten(line, 62), fontsize=9.5, color=INK,
                       fontweight=weight, va="top", family="monospace")

        # what's real
        panel.text(0.0, 0.035, "Real code: hub, Search, NLP (Ani), claw adapter + packet.py\n"
                   "Simulated: flight + position, camera, NFC"
                   + ("" if demo.esp32 is None else ", ESP32 board"),
                   fontsize=9.5, color=MUTED, va="bottom")


def shorten(text, length):
    return text if len(text) <= length else text[:length - 3] + "..."


def describe(interpretation):
    """One line: how the sentence was read and what it became."""
    parts = []
    for command in interpretation.commands:
        name = command["cmd"]
        if name in ("retrieve", "location_hint"):
            parts.append(name + " " + command["color"])
        elif name == "avoid_region":
            parts.append("avoid " + command["region"])
        elif name == "abort":
            parts.append("abort" + (" (stealth)" if command.get("stealth") else ""))
        else:
            parts.append(name)
    if not parts:
        parts.append("not understood")
    return "%s %.2f s: %s" % (interpretation.source, interpretation.latency_s, ", ".join(parts))


# ----------------------------------------------------------------------
# Ways to run
# ----------------------------------------------------------------------


def run_live(args):
    demo = Demo(args, echo=True, background_voice=True)
    view = None
    if not args.no_window:
        import matplotlib.pyplot as plt
        plt.ion()
        view = MissionView(plt, demo)
        plt.show(block=False)

    if args.type:
        print("Type the leader's sentences here (e.g. 'Retrieve the red box', 'turn on').")
        demo.voice.listen_to_console()
    launched_at = time.monotonic()
    last_draw = [0.0]

    def on_tick(hub, now):
        demo.say_scripted_lines(now - launched_at, interpret_now=False)
        if view is None or now - last_draw[0] < 0.2:   # redraw ~5 times a second
            return
        last_draw[0] = now
        view.draw(now)
        view.plt.pause(0.001)

    print("Mission running. Ctrl+C to stop.\n")
    try:
        run(demo.hub, on_tick=on_tick)
    except KeyboardInterrupt:
        print("\nStopped by hand.")
    finally:
        demo.close()
    print("\nState history: " + " -> ".join(STATE_LABELS[s] for s in demo.hub.state_history))
    if view is not None:
        view.draw(time.monotonic())
        view.plt.ioff()
        view.plt.show()


def simulate(args, on_frame, step):
    """Run the scripted mission in simulated time; on_frame(demo, now) after each tick."""
    demo = Demo(args, echo=False, background_voice=False)
    now = 0.0
    try:
        while demo.hub.state != State.FINISH and now < 600:
            demo.say_scripted_lines(now, interpret_now=True)
            demo.hub.tick(now)
            if on_frame(demo, now) is False:
                break
            now = round(now + step, 6)
    finally:
        demo.close()
    return demo


def record_video(args):
    """Render the scripted mission to a video, in simulated time (no waiting)."""
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.animation import FFMpegWriter

    fps = 30
    view_holder = {}
    temporary = args.record + ".partial.mp4"
    writer = FFMpegWriter(fps=fps, codec="libx264", extra_args=["-pix_fmt", "yuv420p", "-crf", "20"])

    def on_frame(demo, now):
        if "view" not in view_holder:
            view_holder["view"] = MissionView(plt, demo)
            writer.setup(view_holder["view"].figure, temporary, dpi=100)
        view_holder["view"].draw(now)
        writer.grab_frame()

    demo = simulate(args, on_frame, args.video_speed / fps)
    for hold in range(fps * 3):          # hold the last frame for 3 s
        writer.grab_frame()
    writer.finish()
    os.replace(temporary, args.record)
    print("Saved " + args.record + " (" + " -> ".join(STATE_LABELS[s] for s in demo.hub.state_history) + ")")


def save_stills(args):
    """Save full-size PNG frames at chosen mission times (for checking the look)."""
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    wanted = sorted(float(t) for t in args.still_times.split(","))
    view_holder = {}

    def on_frame(demo, now):
        if "view" not in view_holder:
            view_holder["view"] = MissionView(plt, demo)
        view = view_holder["view"]
        view.draw(now)
        if wanted and now >= wanted[0]:
            path = args.stills + "_%05.1f.png" % wanted[0]
            view.figure.savefig(path, dpi=100, facecolor=BG)
            print("Saved " + path + " (" + demo.hub.state.name + ")")
            wanted.pop(0)
        return True                              # run to the end for the final picture

    demo = simulate(args, on_frame, 0.1)
    if demo.hub.state == State.FINISH:          # always keep the final picture too
        path = args.stills + "_final.png"
        view_holder["view"].figure.savefig(path, dpi=100, facecolor=BG)
        print("Saved " + path + " (FINISH)")


def main():
    parser = argparse.ArgumentParser(description="Leader's Intent + hub + Search + claw demo.")
    add_config_options(parser)
    parser.add_argument("--type", action="store_true", help="type the leader's sentences yourself")
    parser.add_argument("--llm", nargs="?", const="http://127.0.0.1:8081", default="",
                        metavar="URL", help="use Ani's local model (llama-server)")
    parser.add_argument("--claw-port", default="", help="real claw ESP32 serial port, e.g. /dev/ttyUSB0")
    parser.add_argument("--takeoff-heading", type=float, default=0.0,
                        help="compass direction of the field's +x wall, degrees (autopilot yaw at takeoff)")
    parser.add_argument("--speed", type=float, default=1.0, help="simulated drone speed, m/s")
    parser.add_argument("--no-window", action="store_true", help="terminal log only")
    parser.add_argument("--record", default="", help="render a backup video to this .mp4 instead")
    parser.add_argument("--video-speed", type=float, default=2.0, help="video plays this many times faster")
    parser.add_argument("--stills", default="", help="save PNG frames with this path prefix (testing)")
    parser.add_argument("--still-times", default="5,14,32,45,70", help="mission times for --stills")
    args = parser.parse_args()

    if args.stills:
        save_stills(args)
    elif args.record:
        record_video(args)
    else:
        run_live(args)


if __name__ == "__main__":
    main()
