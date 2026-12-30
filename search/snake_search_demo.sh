#!/usr/bin/env bash
# Draws the snake planner in a set of common scenarios and edge cases.
#
# Usage (from anywhere):   bash search/snake_search_demo.sh
# Output:                  search/plots/*.png   (git-ignored)
# Needs:                   python3 and matplotlib  (pip install matplotlib)

set -e

# Run from the repo root, wherever the script is called from.
# (plot_snake.py imports search and command_center from there.)
cd "$(dirname "$0")/.."

OUT="search/plots"
mkdir -p "$OUT"

if ! python3 -c "import matplotlib" 2>/dev/null; then
    echo "matplotlib is missing. Install it with:  pip install matplotlib"
    exit 1
fi

# plot NAME "DESCRIPTION" [plot_snake.py options...]
plot() {
    name="$1"
    description="$2"
    shift 2
    printf "%-26s %s\n" "$name" "$description"
    python3 search/plot_snake.py --out "$OUT/$name.png" "$@" > /dev/null
}

echo "Drawing scenarios into $OUT/ ..."
echo

# --- Everyday cases ---------------------------------------------------
plot 01_open_field         "Full sweep, nothing in the way"
plot 02_target_found       "Yellow cube found mid-sweep" \
     --cube yellow,9.5,7.0
plot 03_tighter_spacing    "1.5 m between legs: more legs, longer flight" \
     --spacing 1.5
plot 04_uneven_spacing     "1.7 m spacing doesn't divide the field: extra last leg" \
     --spacing 1.7

# --- Avoid zones (route keeps 0.6 m clearance) ------------------------
plot 05_zone_mid_leg       "Zone in the open: leg detours around it" \
     --zones "5,4,8,6"
plot 06_zone_on_step_over  "Zone between two legs: the hop side-steps it" \
     --zones "0,3.5,2,4.5"
plot 07_zone_on_wall       "Zone touching a wall: leg flies along its edge" \
     --zones "0,4.5,2.5,5.5"
plot 08_zone_in_corner     "Zone in the far corner" \
     --zones "11.7,11.7,13.716,13.716"
plot 09_two_zones_and_cube "Two zones plus a target" \
     --zones "5,4,8,6;0,7.5,2,8.5" --cube yellow,9.5,9.0

# --- Zones that cut the field (coverage limited, never crossed) ------
plot 10_wall_to_wall       "Zone spans top to bottom: far side unreachable, cube not found" \
     --zones "6,0,7,13.7" --cube red,10,9
plot 11_full_width         "Zone spans left to right: only bottom half swept" \
     --zones "0,6,13.716,7"
plot 12_stacked_wall       "Two touching zones form one wall" \
     --zones "6,0,7,7;6,6.5,7,13.716"
plot 13_gap_between_zones  "Offset zones leave a passage: whole field reachable" \
     --zones "2,0,4,7;8,6.5,10,13.716"

echo
echo "Done. Open the images in $OUT/"