"""demo: the hub flies a pretend mission and drives the REAL claw.

What's real and what's pretend:
    Search (snake planner) ........ real
    Command center hub ............ real
    Claw (Hudson + Sriram) ........ real, through the claw adapter (--claw-port)
    Voice, camera, flight, RFID ... pretend (fakes.py)

Run from the repo root:

    # Real claw on the bench (ESP32 plugged in over USB):
    python demo/claw_mission_demo.py --claw-port /dev/ttyUSB0

    # No hardware: a pretend claw stands in
    python demo/claw_mission_demo.py

    # Terminal only (no window)
    python demo/claw_mission_demo.py --no-window

    # Render a backup video (pretend claw, simulated time, no waiting)
    python demo/claw_mission_demo.py --record demo/backup.mp4

Needs: matplotlib, pyserial (real claw only), ffmpeg (video only).
"""

import argparse
import math
import os
import sys
import time

# Let this script import the project's packages when run from the repo root.
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from command_center.fakes import FakeCamera, FakeClaw, FakeFlight, FakePayload, FakeVoice  # noqa: E402
from command_center.hub import HOME_POSITION, Hub, Modules, State, run  # noqa: E402
from command_center.types import CubeColor  # noqa: E402
from search.snake_planner import SnakePlanner  # noqa: E402

FIELD_SIZE = 13.716
SPACING = 2.0
MARGIN = 1.0

# Colors (one job each)
BG = "#f8f8f6"
INK = "#222222"
MUTED = "#666666"
PATH_COLOR = "#2a78d6"
COVERAGE_COLOR = "#dbe8f9"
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
# Building the mission
# ----------------------------------------------------------------------


def parse_cube(text):
    parts = text.split(",")
    return (CubeColor(parts[0].lower()), float(parts[1]), float(parts[2]))


def build_mission(cube, claw, speed, log):
    """The hub wired to the real Search, the given claw, and fakes for the rest."""
    color = cube[0]
    flight = FakeFlight(speed=speed)
    voice = FakeVoice([
        (0.5, {"kind": "target", "color": color}),   # pretend Ani: "find the red cube"
        (1.5, {"kind": "start"}),
    ])
    modules = Modules(
        search=SnakePlanner(FIELD_SIZE, FIELD_SIZE, 1.3, SPACING, MARGIN),
        pose_source=flight,
        camera=FakeCamera(flight, [cube], home=HOME_POSITION),
        voice=voice,
        flight=flight,
        claw=claw,
        payload=FakePayload(message="CUBE ID 7"),
    )
    return Hub(modules, log=log), flight


class Logbook:
    """Collects hub log lines; optionally prints them, highlighting state changes."""

    def __init__(self, echo=True):
        self.lines = []
        self.echo = echo
        self.use_color = echo and sys.stdout.isatty()

    def __call__(self, line):
        self.lines.append(line)
        if not self.echo:
            return
        if " -> " in line and self.use_color:
            print("\033[1;34m" + line + "\033[0m")      # bold blue: state change
        elif "PICKUP" in line and self.use_color:
            print("\033[1;31m" + line + "\033[0m")
        else:
            print(line)


# ----------------------------------------------------------------------
# The picture
# ----------------------------------------------------------------------


class MissionView:
    """Draws the field, the drone, the cube, the current state, and the claw."""

    def __init__(self, plt, cube):
        self.plt = plt
        self.cube = cube
        self.figure = plt.figure(figsize=(12.8, 7.2), dpi=100)   # 1280 x 720
        self.figure.patch.set_facecolor(BG)
        self.field = self.figure.add_axes([0.03, 0.06, 0.52, 0.88])
        self.panel = self.figure.add_axes([0.58, 0.06, 0.40, 0.88])
        self.trail_x = []
        self.trail_y = []

    def draw(self, hub, flight, claw, log_lines, now):
        from matplotlib.patches import Circle, FancyBboxPatch, Rectangle

        self.trail_x.append(flight.x)
        self.trail_y.append(flight.y)

        # ---- field ----
        ax = self.field
        ax.clear()
        ax.set_facecolor(BG)
        ax.set_xlim(-0.5, FIELD_SIZE + 0.5)
        ax.set_ylim(-0.5, FIELD_SIZE + 0.5)
        ax.set_aspect("equal")
        ax.set_xticks([])
        ax.set_yticks([])
        for spine in ax.spines.values():
            spine.set_visible(False)
        ax.add_patch(Rectangle((0, 0), FIELD_SIZE, FIELD_SIZE, fill=False, edgecolor="#444444",
                               linewidth=2))
        ax.add_patch(Rectangle((0, 0), 1.5, 1.5, facecolor="#e4f4ee", edgecolor="#6fb39a",
                               linewidth=1.2, zorder=2))
        ax.text(0.75, 0.75, "start", ha="center", va="center", fontsize=9, color="#24594a",
                zorder=2)

        # camera coverage (clipped to the walls) and flight trail
        walls = Rectangle((0, 0), FIELD_SIZE, FIELD_SIZE, transform=ax.transData)
        for i in range(0, len(self.trail_x), 4):
            seen = Circle((self.trail_x[i], self.trail_y[i]), SPACING / 2,
                          color=COVERAGE_COLOR, linewidth=0, zorder=1)
            ax.add_patch(seen)
            seen.set_clip_path(walls)
        ax.plot(self.trail_x, self.trail_y, color=PATH_COLOR, linewidth=2, zorder=3)

        # the cube: on the floor, or carried by the drone
        color, cube_x, cube_y = self.cube
        if hub.cube_retrieved:
            cube_x, cube_y = flight.x, flight.y - 0.75   # carried: drawn just below the drone
            ax.plot([flight.x, cube_x], [flight.y, cube_y + 0.25], color=INK, linewidth=1.5,
                    zorder=4)
        ax.add_patch(Rectangle((cube_x - 0.25, cube_y - 0.25), 0.5, 0.5,
                               facecolor=CUBE_DRAW[color], edgecolor="white", linewidth=1.5,
                               zorder=4))

        # the drone (bigger when higher)
        size = 0.32 + 0.12 * max(flight.z, 0.0)
        ax.add_patch(Circle((flight.x, flight.y), size, facecolor="none", edgecolor=INK,
                            linewidth=2.4, zorder=5))
        ax.add_patch(Circle((flight.x, flight.y), size * 0.35, color=INK, zorder=6))
        ax.set_title("Field (13.7 m square), seen from above", fontsize=12, color=INK,
                     loc="left")

        # ---- panel ----
        panel = self.panel
        panel.clear()
        panel.set_facecolor(BG)
        panel.set_xlim(0, 1)
        panel.set_ylim(0, 1)
        panel.axis("off")

        panel.text(0.0, 0.97, "Mission state", fontsize=12, color=MUTED, va="top")
        state_color = "#d03b3b" if hub.state == State.PICKUP else PATH_COLOR
        panel.text(0.0, 0.90, STATE_LABELS[hub.state], fontsize=30, fontweight="bold",
                   color=state_color, va="top")

        elapsed = 0.0 if hub.mission_start_time is None else now - hub.mission_start_time
        panel.text(0.0, 0.76, "Mission time  %.1f s" % max(elapsed, 0.0), fontsize=13,
                   color=INK, va="top")
        panel.text(0.0, 0.70, "Target  " + color.value + " cube", fontsize=13, color=INK,
                   va="top")

        claw_state = claw.get_state(now)
        panel.text(0.0, 0.62, "Claw", fontsize=12, color=MUTED, va="top")
        panel.add_patch(FancyBboxPatch((0.0, 0.50), 0.34, 0.07, boxstyle="round,pad=0.01",
                                       facecolor=CLAW_COLORS.get(claw_state, "#999999"),
                                       edgecolor="none"))
        panel.text(0.17, 0.535, claw_state, fontsize=15, fontweight="bold", color="white",
                   ha="center", va="center")
        panel.text(0.38, 0.535, getattr(claw, "label", ""), fontsize=10.5, color=MUTED,
                   va="center")

        panel.text(0.0, 0.035, "Real: hub, Search, claw" + ("" if "pretend" in getattr(claw, "label", "") else "") +
                   "     Pretend: voice, camera, flight, RFID", fontsize=10.5, color=MUTED, va="top")
        panel.text(0.0, 0.44, "Hub log", fontsize=12, color=MUTED, va="top")
        recent = log_lines[-8:]
        for i in range(len(recent)):
            line = recent[i]
            weight = "bold" if " -> " in line else "normal"
            panel.text(0.0, 0.39 - i * 0.042, line[:58], fontsize=10, color=INK,
                       fontweight=weight, va="top", family="monospace")


# ----------------------------------------------------------------------
# Three ways to run
# ----------------------------------------------------------------------


def make_claw(port):
    if port:
        from command_center.adapters.claw_adapter import ClawAdapter
        print("Opening the real claw on " + port + " (the ESP32 reboots; ~2 s) ...")
        claw = ClawAdapter.open(port)
        claw.label = "real claw via adapter (" + port + ")"
        return claw
    claw = FakeClaw()
    claw.label = "pretend claw (no hardware)"
    return claw


def run_live(args, cube):
    claw = make_claw(args.claw_port)
    logbook = Logbook(echo=True)
    hub, flight = build_mission(cube, claw, args.speed, logbook)

    view = None
    if not args.no_window:
        import matplotlib.pyplot as plt
        plt.ion()
        view = MissionView(plt, cube)
        plt.show(block=False)

    last_draw = [0.0]

    def on_tick(hub_now, now):
        if view is None or now - last_draw[0] < 0.2:   # redraw ~5 times a second
            return
        last_draw[0] = now
        view.draw(hub_now, flight, claw, logbook.lines, now)
        view.plt.pause(0.001)

    print("Mission starting. Ctrl+C to stop.\n")
    try:
        run(hub, on_tick=on_tick)
    except KeyboardInterrupt:
        print("\nStopped by hand.")
    finally:
        if args.claw_port:
            claw.close()
    print("\nState history: " + " -> ".join(STATE_LABELS[s] for s in hub.state_history))
    if view is not None:
        view.draw(hub, flight, claw, logbook.lines, time.monotonic())
        view.plt.ioff()
        view.plt.show()


def record_video(args, cube):
    """Render the mission to a video in simulated time (pretend claw)."""
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.animation import FFMpegWriter

    claw = FakeClaw()
    claw.label = "pretend claw (in the live demo: the real one)"
    logbook = Logbook(echo=False)
    hub, flight = build_mission(cube, claw, args.speed, logbook)
    view = MissionView(plt, cube)

    fps = 30
    sim_step = args.video_speed / fps          # simulated seconds per video frame
    temporary = args.record[:-4] + ".partial.mp4" if args.record.endswith(".mp4") else args.record + ".partial.mp4"
    writer = FFMpegWriter(fps=fps, codec="libx264", extra_args=["-pix_fmt", "yuv420p", "-crf", "20"])

    now = 0.0
    with writer.saving(view.figure, temporary, dpi=100):
        while hub.state != State.FINISH and now < 600:
            hub.tick(now)
            view.draw(hub, flight, claw, logbook.lines, now)
            writer.grab_frame()
            now = now + sim_step
        for hold in range(fps * 3):                 # hold the last frame for 3 s
            writer.grab_frame()
    os.replace(temporary, args.record)
    print("Saved " + args.record + " (" + " -> ".join(STATE_LABELS[s] for s in hub.state_history) + ")")


def save_stills(args, cube, times):
    """Save full-size PNG frames at chosen mission times (for checking the look)."""
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    claw = FakeClaw()
    claw.label = "pretend claw (in the live demo: the real one)"
    logbook = Logbook(echo=False)
    hub, flight = build_mission(cube, claw, args.speed, logbook)
    view = MissionView(plt, cube)
    wanted = sorted(times)
    now = 0.0
    while wanted and now < 600:
        hub.tick(now)
        view.draw(hub, flight, claw, logbook.lines, now)
        if now >= wanted[0]:
            path = args.stills + "_%04.1f.png" % wanted[0]
            view.figure.savefig(path, dpi=100, facecolor=BG)
            print("Saved " + path + " (" + hub.state.name + ")")
            wanted.pop(0)
        now = round(now + 0.1, 6)


def main():
    parser = argparse.ArgumentParser(description="Hub + Search + claw demo mission.")
    parser.add_argument("--claw-port", default="", help="serial port of the claw's ESP32, e.g. /dev/ttyUSB0")
    parser.add_argument("--cube", default="red,5.0,3.0", help='target cube "color,x,y" (meters)')
    parser.add_argument("--speed", type=float, default=1.0, help="pretend drone speed, m/s")
    parser.add_argument("--no-window", action="store_true", help="terminal log only")
    parser.add_argument("--record", default="", help="render a backup video to this .mp4 instead")
    parser.add_argument("--video-speed", type=float, default=2.0, help="video plays this many times faster")
    parser.add_argument("--stills", default="", help="save PNG frames with this path prefix (testing)")
    parser.add_argument("--still-times", default="3,20,30,40", help="mission times for --stills")
    args = parser.parse_args()

    cube = parse_cube(args.cube)
    if args.stills:
        times = [float(t) for t in args.still_times.split(",")]
        save_stills(args, cube, times)
    elif args.record:
        record_video(args, cube)
    else:
        run_live(args, cube)


if __name__ == "__main__":
    main()
