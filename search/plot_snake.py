"""Draw what the snake planner actually does, as a picture.

Runs the REAL planner (search/snake_planner.py) with a simulated drone that
flies toward each waypoint at a fixed speed, and a simulated camera that
"sees" a cube when the drone is within spacing/2 of it. Saves a PNG.

Command-line options (all optional; defaults match the real competition setup).
    --field     Field size in meters, square (default 13.716 = 15 yd).

    --spacing   Meters between snake legs. Smaller = more legs, better
                coverage, longer flight. Should come from the camera footprint (Q4).

    --margin    Meters the drone stays away from the walls.

    --altitude  Flight height in meters (sets waypoint z; doesn't change the drawing).

    --speed     Simulated drone speed in m/s. Only affects the flight time shown.

    --zones     Avoid zones as "x0,y0,x1,y1", separated by ";" for several.
                Example: "5,4,8,6;0,7.5,2,8.5"

    --cube      Target cube as "color,x,y" (red, blue, yellow, black).

                The simulated camera sees it within spacing/2 of the drone.
                
    --out       Where to save the image (default plots/snake_plan.png).

Run from the repo root (images go to plots/, which is git-ignored):
    python search/plot_snake.py
    python search/plot_snake.py --zones "5,4,8,6" --cube yellow,6.4,9.0
    python search/plot_snake.py --zones "5,4,8,6;0,3.5,2,4.5" --spacing 1.5 --out zones.png

Needs matplotlib:  pip install matplotlib
"""

import argparse
import math
import os
import sys

import matplotlib

matplotlib.use("Agg")  # draw to a file, no window needed
import matplotlib.pyplot as plt
from matplotlib.patches import Circle, Polygon, Rectangle

# Let this script import the project's packages when run from the repo root.
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from command_center.types import CubeColor, Detection, Pose, SearchStatus  # noqa: E402
from search.snake_planner import SnakePlanner  # noqa: E402

# Colors (one job each).
COVERAGE_COLOR = "#cde2fb"   # light blue: what the camera has seen
PATH_COLOR = "#2a78d6"       # blue: where the drone flew
ZONE_COLOR = "#eb6834"       # orange: avoid zones
WALL_COLOR = "#444444"
TEXT_COLOR = "#222222"

CUBE_DRAW_COLORS = {
    CubeColor.RED: "#d03b3b",
    CubeColor.BLUE: "#1c5cab",
    CubeColor.YELLOW: "#eda100",
    CubeColor.BLACK: "#111111",
}

TICK_SECONDS = 0.1  # the hub calls update() at about 10 Hz


def parse_zones(text):
    """'x0,y0,x1,y1;x0,y0,x1,y1' -> list of 4-number tuples."""
    zones = []
    if not text:
        return zones
    for part in text.split(";"):
        numbers = part.split(",")
        zones.append((float(numbers[0]), float(numbers[1]), float(numbers[2]), float(numbers[3])))
    return zones


def parse_cube(text):
    """'yellow,6.4,9.0' -> (CubeColor.YELLOW, 6.4, 9.0), or None."""
    if not text:
        return None
    parts = text.split(",")
    return (CubeColor(parts[0]), float(parts[1]), float(parts[2]))


def simulate(planner, cube, camera_half_width, speed, max_seconds=900):
    """Fly a simulated drone using the planner's answers.

    Returns a dict with the flown path, where the target was located (if it
    was), the final status, and the simulated time taken.
    """
    x = 0.0
    y = 0.0
    now = 0.0
    step_length = speed * TICK_SECONDS
    flown_path = [(x, y)]
    located_at = None
    result = None

    while now < max_seconds:
        # Simulated camera: sees the cube when it's inside the camera strip.
        detections = []
        if cube is not None:
            cube_color, cube_x, cube_y = cube
            if math.hypot(cube_x - x, cube_y - y) <= camera_half_width:
                detections.append(Detection(cube_color, cube_x, cube_y, 0.08, 0.9, now))

        result = planner.update(Pose(x, y, planner.altitude, 0.0, True, now), detections, now)

        if result.status == SearchStatus.TARGET_LOCATED:
            located_at = (x, y)
            break
        if result.status != SearchStatus.SEARCHING:
            break

        # Fly one tick toward the waypoint.
        target_x = result.waypoint[0]
        target_y = result.waypoint[1]
        distance = math.hypot(target_x - x, target_y - y)
        if distance <= step_length:
            x = target_x
            y = target_y
        else:
            x = x + (target_x - x) / distance * step_length
            y = y + (target_y - y) / distance * step_length
        flown_path.append((x, y))
        now = now + TICK_SECONDS

    return {
        "path": flown_path,
        "located_at": located_at,
        "status": result.status,
        "seconds": now,
    }


def draw_coverage(axes, path, half_width):
    """Paint the strip the camera saw: every path segment, half_width each side."""
    for i in range(len(path) - 1):
        ax_, ay_ = path[i]
        bx_, by_ = path[i + 1]
        length = math.hypot(bx_ - ax_, by_ - ay_)
        if length == 0:
            continue
        # Unit vector perpendicular to the segment, scaled to the half width.
        normal_x = -(by_ - ay_) / length * half_width
        normal_y = (bx_ - ax_) / length * half_width
        corners = [
            (ax_ + normal_x, ay_ + normal_y),
            (bx_ + normal_x, by_ + normal_y),
            (bx_ - normal_x, by_ - normal_y),
            (ax_ - normal_x, ay_ - normal_y),
        ]
        axes.add_patch(Polygon(corners, color=COVERAGE_COLOR, linewidth=0, zorder=1))
    # Round the corners where segments meet.
    for px, py in path:
        axes.add_patch(Circle((px, py), half_width, color=COVERAGE_COLOR, linewidth=0, zorder=1))


def main():
    parser = argparse.ArgumentParser(description="Plot the snake planner's route.")
    parser.add_argument("--field", type=float, default=13.716, help="field size, meters")
    parser.add_argument("--spacing", type=float, default=2.0, help="meters between legs")
    parser.add_argument("--margin", type=float, default=1.0, help="meters from walls")
    parser.add_argument("--altitude", type=float, default=1.3, help="meters")
    parser.add_argument("--speed", type=float, default=1.0, help="drone speed, m/s")
    parser.add_argument("--zones", default="", help='avoid zones "x0,y0,x1,y1;..."')
    parser.add_argument("--cube", default="", help='target cube "color,x,y"')
    parser.add_argument("--out", default=os.path.join("search", "plots", "snake_plan.png"),
                        help="output image file (default: plots/, which git ignores)")
    args = parser.parse_args()

    zones = parse_zones(args.zones)
    cube = parse_cube(args.cube)
    camera_half_width = args.spacing / 2

    planner = SnakePlanner(args.field, args.field, args.altitude, args.spacing, args.margin)
    planner.set_avoid(zones)
    if cube is not None:
        planner.set_target(cube[0])

    outcome = simulate(planner, cube, camera_half_width, args.speed)

    # ---- Draw ----
    figure, axes = plt.subplots(figsize=(7.5, 7.5))

    # Clip everything to the field so the coverage strip doesn't spill past the walls.
    field_clip = Rectangle((0, 0), args.field, args.field, transform=axes.transData)

    draw_coverage(axes, outcome["path"], camera_half_width)
    for patch in axes.patches:
        patch.set_clip_path(field_clip)

    # Avoid zones.
    for x_low, y_low, x_high, y_high in zones:
        axes.add_patch(Rectangle(
            (min(x_low, x_high), min(y_low, y_high)),
            abs(x_high - x_low), abs(y_high - y_low),
            facecolor="none", edgecolor=ZONE_COLOR, hatch="///", linewidth=2, zorder=3,
        ))

    # Walls and the margin line.
    axes.add_patch(Rectangle((0, 0), args.field, args.field,
                             fill=False, edgecolor=WALL_COLOR, linewidth=2, zorder=4))
    axes.add_patch(Rectangle((args.margin, args.margin),
                             args.field - 2 * args.margin, args.field - 2 * args.margin,
                             fill=False, edgecolor=WALL_COLOR, linewidth=0.8,
                             linestyle="--", zorder=4))

    # Flight path.
    path_x = []
    path_y = []
    for px, py in outcome["path"]:
        path_x.append(px)
        path_y.append(py)
    axes.plot(path_x, path_y, color=PATH_COLOR, linewidth=2, zorder=5)

    # Planned waypoints, numbered in flight order.
    for index in range(len(planner.waypoints)):
        leg_number, waypoint = planner.waypoints[index]
        axes.plot(waypoint[0], waypoint[1], "o", color=PATH_COLOR, markersize=5, zorder=6)
        axes.annotate(str(index + 1), (waypoint[0], waypoint[1]),
                      textcoords="offset points", xytext=(4, 4),
                      fontsize=7, color=TEXT_COLOR, zorder=7)

    # Start zone.
    axes.plot(0, 0, "s", color=WALL_COLOR, markersize=10, zorder=6)
    axes.annotate("start", (0, 0), textcoords="offset points", xytext=(8, 6),
                  fontsize=9, color=TEXT_COLOR)

    # Target cube and where it was confirmed.
    if cube is not None:
        cube_color, cube_x, cube_y = cube
        axes.plot(cube_x, cube_y, "s", markersize=12, zorder=8,
                  color=CUBE_DRAW_COLORS[cube_color], markeredgecolor="white")
        axes.annotate(cube_color.value + " cube", (cube_x, cube_y),
                      textcoords="offset points", xytext=(10, -4),
                      fontsize=9, color=TEXT_COLOR)
    if outcome["located_at"] is not None:
        lx, ly = outcome["located_at"]
        axes.plot(lx, ly, "*", markersize=16, color=TEXT_COLOR, zorder=9)
        axes.annotate("confirmed here", (lx, ly), textcoords="offset points",
                      xytext=(8, 8), fontsize=9, color=TEXT_COLOR)

    # Labels.
    title = "Snake search: " + outcome["status"].value
    subtitle = ("spacing " + str(args.spacing) + " m, margin " + str(args.margin)
                + " m, " + str(len(planner.waypoints)) + " waypoints, "
                + str(round(outcome["seconds"])) + " s at " + str(args.speed) + " m/s")
    axes.set_title(title + "\n" + subtitle, fontsize=11, color=TEXT_COLOR, loc="left")
    axes.set_xlabel("x (m)")
    axes.set_ylabel("y (m)")
    axes.set_xlim(-0.5, args.field + 0.5)
    axes.set_ylim(-0.5, args.field + 0.5)
    axes.set_aspect("equal")
    axes.grid(color="#e6e6e6", linewidth=0.5)
    axes.set_axisbelow(True)

    # Legend: what each color means (so it's never color alone).
    legend_items = [
        plt.Line2D([], [], color=PATH_COLOR, linewidth=2, label="flight path"),
        plt.Line2D([], [], color=PATH_COLOR, marker="o", linestyle="", label="waypoint (flight order)"),
        Rectangle((0, 0), 1, 1, color=COVERAGE_COLOR, label="camera coverage"),
        plt.Line2D([], [], color=WALL_COLOR, linestyle="--", label="margin"),
    ]
    if zones:
        legend_items.append(Rectangle((0, 0), 1, 1, facecolor="none", edgecolor=ZONE_COLOR,
                                      hatch="///", label="avoid zone"))
    axes.legend(handles=legend_items, loc="upper center", bbox_to_anchor=(0.5, -0.08),
                ncol=3, fontsize=8, frameon=False)

    figure.tight_layout()
    output_folder = os.path.dirname(args.out)
    if output_folder:
        os.makedirs(output_folder, exist_ok=True)
    figure.savefig(args.out, dpi=150)
    print("Saved " + args.out + ": " + outcome["status"].value
          + " after " + str(round(outcome["seconds"])) + " s")


if __name__ == "__main__":
    main()