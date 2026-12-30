"""The mission display: the field map, the mission panel, and the camera's view.

Same look as the weekly demos, drawn from a running main.Mission:
    left     the field from above: start zone, avoid zones, the planned route,
             the flight trail, cubes, and the drone. On the way home it zooms
             to the start zone at true scale (SYS-13 landing check).
    top right  the CAMERA: the actual photo Isaac's model looked at, with its
             box and confidence (proof the real model is running).
    right    mission state, time, target, claw, NFC, what the leader said,
             the hub's decisions, and which pieces are real vs. simulated.

    view = MissionView(plt, mission)
    view.track()            # every hub tick (cheap: remembers the flight trail)
    view.draw(now)          # whenever a picture is wanted (slow: ~0.1 s)

Used by main.py --window / --record / --stills. Needs matplotlib (and Pillow
for the camera photos; it comes with matplotlib).
"""

from __future__ import annotations

from command_center.field_frame import FieldFrame
from command_center.hub import State
from command_center.mission_config import home_position, to_field_config
from nlp.field_geometry import start_zone_rect

# Colors (one job each)
BG = "#f8f8f6"
INK = "#222222"
MUTED = "#666666"
PATH_COLOR = "#2a78d6"
ROUTE_COLOR = "#9bbbe6"
COVERAGE_COLOR = "#dbe8f9"
AVOID_COLOR = "#d03b3b"
GOOD_COLOR = "#1b8a5a"
LEADER_COLOR = "#7a3a8c"
CUBE_DRAW = {"red": "#d03b3b", "blue": "#1c5cab", "yellow": "#eda100", "black": "#111111"}
CLAW_COLORS = {"OPEN": "#1baf7a", "CLOSED": "#d03b3b", "MOVING": "#eda100",
               "FAULT": "#7a2e10", "UNKNOWN": "#999999"}

STATE_LABELS = {
    State.STANDBY: "Standby", State.TAKEOFF: "Takeoff", State.SEARCH: "Search",
    State.CENTER_ON_CUBE: "Center on cube", State.LAND: "Land", State.PICKUP: "Pickup",
    State.READ_NFC: "Read NFC", State.RETURN: "Return",
    State.CENTER_ON_START: "Center on start", State.FINISH: "Finish",
    State.EMERGENCY_LAND: "Emergency land",
}

ZOOM_STATES = (State.CENTER_ON_START, State.LAND, State.FINISH)


def color_name(color):
    return getattr(color, "value", color)


def shorten(text, length):
    return text if len(text) <= length else text[:length - 3] + "..."


def describe(interpretation):
    """One line: how the leader's input was read and what it became."""
    parts = []
    for command in interpretation.commands:
        name = command.get("cmd", "?")
        if name in ("retrieve", "location_hint"):
            parts.append(name + " " + str(command.get("color")))
        elif name == "avoid_region":
            parts.append("avoid " + str(command.get("region")))
        elif name == "abort":
            parts.append("abort" + (" (stealth)" if command.get("stealth") else ""))
        else:
            parts.append(name)
    if not parts:
        parts.append("not understood")
    return "%s %.2f s: %s" % (interpretation.source, interpretation.latency_s, ", ".join(parts))


class MissionView:
    """Draws one main.Mission. plt: matplotlib.pyplot (any backend)."""

    def __init__(self, plt, mission):
        self.plt = plt
        self.mission = mission
        self.figure = plt.figure(figsize=(12.8, 7.2), dpi=100)   # 1280 x 720 (video size)
        self.figure.patch.set_facecolor(BG)
        self.field_axes = self.figure.add_axes([0.02, 0.12, 0.50, 0.81])
        self.panel = self.figure.add_axes([0.55, 0.03, 0.44, 0.94])
        self.camera_axes = self.figure.add_axes([0.845, 0.70, 0.15, 0.25])
        self.camera_axes.set_anchor("W")                 # photo flush left, title fits
        home = home_position(mission.config)
        self.frame = FieldFrame(home[0], home[1], 0.0)   # placement rule: nose along +x
        self.trail_x = []
        self.trail_y = []
        self.photos = {}                                 # photo path -> loaded image

    def track(self):
        """Remember where the drone is, for the flight trail."""
        drone = self.mission.world.drone
        self.trail_x.append(drone.x)
        self.trail_y.append(drone.y)

    def draw(self, now):
        if not self.trail_x:
            self.track()
        self.draw_field()
        self.draw_panel(now)
        self.draw_camera()

    # -- the field -------------------------------------------------------------

    def draw_field(self):
        from matplotlib.patches import Circle, Rectangle

        mission = self.mission
        hub = mission.hub
        world = mission.world
        drone = world.drone
        search = mission.search
        config = mission.config
        width = search.field_width
        length = search.field_length

        zoomed = hub.heading_home and hub.state in ZOOM_STATES
        ax = self.field_axes
        ax.clear()
        ax.set_facecolor(BG)
        if zoomed:
            view = config.start_zone_m + 1.2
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

        x0, y0, x1, y1 = start_zone_rect(to_field_config(config))
        ax.add_patch(Rectangle((x0, y0), x1 - x0, y1 - y0, facecolor="#e4f4ee",
                               edgecolor="#6fb39a", linewidth=1.2, zorder=2))
        ax.text((x0 + x1) / 2, (y0 + y1) / 2, "start", ha="center", va="center", fontsize=9,
                color="#24594a", zorder=2)

        for zone_x0, zone_y0, zone_x1, zone_y1 in search.avoid_zones:
            ax.add_patch(Rectangle((zone_x0, zone_y0), zone_x1 - zone_x0, zone_y1 - zone_y0,
                                   facecolor=AVOID_COLOR, alpha=0.10, edgecolor=AVOID_COLOR,
                                   hatch="//", linewidth=1.5, zorder=1))
            ax.text(zone_x0 + 0.2, zone_y1 - 0.2, "avoid", color=AVOID_COLOR, fontsize=10,
                    fontweight="bold", va="top", zorder=2)

        # camera coverage (clipped to the walls), planned route, flight trail
        if not zoomed:
            self.draw_coverage(ax, width, length)
        if hub.state == State.SEARCH:
            remaining = search.waypoints[search.next_waypoint_index:]
            if remaining:
                route_x = [drone.x]                  # each waypoint is (leg, (x, y, z))
                route_y = [drone.y]
                for leg, point in remaining:
                    route_x.append(point[0])
                    route_y.append(point[1])
                ax.plot(route_x, route_y, color=ROUTE_COLOR, linewidth=1.2, linestyle="--",
                        zorder=2)
        ax.plot(self.trail_x, self.trail_y, color=PATH_COLOR, linewidth=2, zorder=3)

        # cubes: the target is outlined; ones Search has confirmed say "seen"
        cube_size = 0.1524 if zoomed else 0.5        # true size when zoomed
        for cube in world.cubes:
            cube_x, cube_y = cube.x, cube.y
            if cube.carried and drone.z > 0.05:      # hanging under the drone
                drop = 0.3 if zoomed else 0.75
                cube_y = drone.y - drop
                ax.plot([drone.x, drone.x], [drone.y, cube_y + cube_size / 2], color=INK,
                        linewidth=1.5, zorder=4)
            is_target = cube.color == hub.target_color
            ax.add_patch(Rectangle((cube_x - cube_size / 2, cube_y - cube_size / 2),
                                   cube_size, cube_size,
                                   facecolor=CUBE_DRAW[color_name(cube.color)],
                                   edgecolor=INK if is_target else "white",
                                   linewidth=2.5 if is_target else 1.5, zorder=4))
            if cube.color in search.confirmed_cubes and not cube.carried and not zoomed:
                ax.text(cube_x + 0.35, cube_y + 0.3, "seen", fontsize=8, color=MUTED, zorder=4)

        # on the way home: the drone's real footprint, then the SYS-13 verdict
        if zoomed:
            half = config.drone_width_m / 2
            ax.add_patch(Rectangle((drone.x - half, drone.y - half), 2 * half, 2 * half,
                                   fill=False, edgecolor=INK, linestyle="--", linewidth=1.2,
                                   zorder=5))
        if hub.landing_margin is not None:
            inside = hub.landing_margin >= 0
            verdict = ("inside start zone, %.2f m to spare" % hub.landing_margin if inside
                       else "OUTSIDE start zone by %.2f m" % -hub.landing_margin)
            ax.text(0.0, y1 + 0.15, ("✓ " if inside else "✗ ") + verdict,
                    fontsize=11, fontweight="bold", color=GOOD_COLOR if inside else AVOID_COLOR,
                    va="bottom", zorder=7)

        # the drone (bigger when higher)
        size = 0.32 + 0.12 * max(drone.z, 0.0)
        if zoomed:
            size = config.drone_width_m / 2 * (0.8 + 0.2 * max(drone.z, 0.0))
        ax.add_patch(Circle((drone.x, drone.y), size, facecolor="none", edgecolor=INK,
                            linewidth=2.4, zorder=5))
        ax.add_patch(Circle((drone.x, drone.y), size * 0.35, color=INK, zorder=6))

        title = "Field %.1f x %.1f m from above, start corner %s" % (
            width, length, config.start_corner)
        if zoomed:
            title = "Zoomed to the start zone (true scale): dashed square = drone, %.2f m wide" % (
                config.drone_width_m)
        ax.set_title(title, fontsize=12, color=INK, loc="left")
        ax.text(0.0, -0.03, "Drawn in the field frame: the start corner is always bottom-left.",
                transform=ax.transAxes, fontsize=9, color=MUTED, va="top")
        north, east, down = self.frame.to_ned(drone.x, drone.y, drone.z)
        down = down + 0.0                              # show 0.00, not -0.00
        ax.text(0.0, -0.075, "Field x %5.2f  y %5.2f  z %4.2f m   ->   autopilot N %+6.2f  "
                "E %+6.2f  D %+5.2f m" % (drone.x, drone.y, drone.z, north, east, down),
                transform=ax.transAxes, fontsize=9.5, color=INK, va="top", family="monospace")

    def draw_coverage(self, ax, width, length):
        """The floor the camera has passed over: one smooth band along the flight trail.

        It's a single very thick line, as wide as the camera's view. Line widths
        are in points (1/72 inch), not meters, so measure how big a meter is on
        screen first. Redone for every picture, so resizing the window is fine.
        """
        from matplotlib.patches import Rectangle

        ax.apply_aspect()                                # settle the final scale first
        left_pixel = ax.transData.transform((0, 0))[0]
        right_pixel = ax.transData.transform((1, 0))[0]
        points_per_meter = (right_pixel - left_pixel) * 72.0 / self.figure.dpi
        view_width_m = 2 * self.mission.world.camera_view.view_radius
        band, = ax.plot(self.trail_x, self.trail_y, color=COVERAGE_COLOR,
                        linewidth=view_width_m * points_per_meter,
                        solid_capstyle="round", solid_joinstyle="round", zorder=1)
        band.set_label("camera coverage")
        band.set_clip_path(Rectangle((0, 0), width, length, transform=ax.transData))

    # -- the panel -------------------------------------------------------------

    def draw_panel(self, now):
        from matplotlib.patches import FancyBboxPatch

        mission = self.mission
        hub = mission.hub
        world = mission.world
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
                   % (max(elapsed, 0.0), mission.config.time_limit_s, target),
                   fontsize=12, color=INK, va="top")

        # claw
        claw_state = world.claw.get_state(now)
        panel.add_patch(FancyBboxPatch((0.0, 0.775), 0.2, 0.05, boxstyle="round,pad=0.008",
                                       facecolor=CLAW_COLORS.get(claw_state, "#999999"),
                                       edgecolor="none"))
        panel.text(0.10, 0.80, "claw " + claw_state, fontsize=11, fontweight="bold",
                   color="white", ha="center", va="center")
        if world.claw_board is not None:
            claw_note = "simulated board\nreceived: " + (
                ", ".join(world.claw_board.commands_received[-3:]) or "-")
        else:
            claw_note = "REAL claw"
        panel.text(0.23, 0.80, claw_note, fontsize=9, color=MUTED, va="center")

        # NFC
        if hub.nfc_message:
            nfc_text, nfc_color = "NFC message: " + hub.nfc_message, GOOD_COLOR
        elif hub.state == State.READ_NFC:
            nfc_text, nfc_color = "NFC: reading the tag...", INK
        else:
            nfc_text, nfc_color = "NFC: no message yet", MUTED
        panel.text(0.0, 0.745, nfc_text, fontsize=11, fontweight="bold", color=nfc_color, va="top")

        # the leader
        panel.text(0.0, 0.69, "Leader (" + mission.voice_label + ")", fontsize=11, color=MUTED,
                   va="top")
        row = 0.655
        for interpretation in mission.voice.heard[-4:]:
            panel.text(0.0, row, '"' + shorten(interpretation.text, 60) + '"', fontsize=10,
                       color=INK, va="top", style="italic")
            panel.text(0.03, row - 0.034, "-> " + describe(interpretation), fontsize=9.5,
                       color=LEADER_COLOR, va="top", family="monospace")
            row = row - 0.074

        # hub log: decisions only (the Leader section above shows the commands)
        panel.text(0.0, 0.345, "Hub log", fontsize=11, color=MUTED, va="top")
        decisions = []
        for line in mission.log.lines:
            if line.startswith("[") and "command: " not in line and "search: " not in line:
                decisions.append(line)
        recent = decisions[-4:]
        for i in range(len(recent)):
            line = recent[i]
            weight = "bold" if " -> " in line else "normal"
            panel.text(0.0, 0.305 - i * 0.036, shorten(line, 62), fontsize=9.5, color=INK,
                       fontweight=weight, va="top", family="monospace")

        # what's real and what's simulated, from this run's options
        panel.text(0.0, 0.035, "\n".join(self.legend_lines()), fontsize=9, color=MUTED,
                   va="bottom", linespacing=1.4)

    def legend_lines(self):
        mission = self.mission
        world = mission.world
        args = mission.args
        voice = {"script": "scripted leader", "keyboard": "typed by you",
                 "i2c": "REAL BrainChip (I2C) + keyboard"}[args.voice]
        camera = ("Isaac's model on real photos" if world.camera_view.model is not None
                  else "true colors (model off)")
        claw = "REAL claw " + args.claw if args.claw else "simulated board"
        nfc = "REAL reader " + args.nfc if args.nfc else "simulated reader"
        return [
            "Real code: hub, Search, NLP, camera / claw / NFC adapters",
            "Voice: %s   Camera: %s" % (voice, camera),
            "Claw: %s   NFC: %s   Flight: simulated" % (claw, nfc),
        ]

    # -- the camera -----------------------------------------------------------

    def draw_camera(self):
        from matplotlib.patches import Rectangle

        ax = self.camera_axes
        ax.clear()
        ax.set_xticks([])
        ax.set_yticks([])
        look = self.mission.world.camera_view.last_look
        if look is None or look.photo is None:
            ax.set_facecolor("#eeeeea")
            ax.text(0.5, 0.5, "no cube in view yet", ha="center", va="center", fontsize=9,
                    color=MUTED, transform=ax.transAxes)
            ax.set_title("Camera", fontsize=10, color=MUTED, loc="left")
            return
        ax.imshow(self.load_photo(look.photo))
        for color, confidence, box in look.found:
            if box is None:
                continue
            x1, y1, x2, y2 = box
            ax.add_patch(Rectangle((x1, y1), x2 - x1, y2 - y1, fill=False,
                                   edgecolor="#00e676", linewidth=2))
            ax.text(x1, y1 - 6, "%s %.0f%%" % (color, 100 * confidence), fontsize=8,
                    color="white", fontweight="bold", va="bottom",
                    bbox={"facecolor": "#00a152", "edgecolor": "none", "pad": 1.5})
        if look.source == "model":
            seen = ", ".join("%s %.0f%%" % (c, 100 * conf) for c, conf, _ in look.found)
            title = "YOLO: " + (seen or "nothing")
        else:
            title = "Camera (model off)"
        ax.set_title(title, fontsize=10, color=INK, loc="left")

    def load_photo(self, path):
        if path not in self.photos:
            from PIL import Image
            self.photos[path] = Image.open(path).copy()
        return self.photos[path]

