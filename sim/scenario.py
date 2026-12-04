"""The scripted simulation story: where the cubes are and what the leader says.

The same story as the weekly demos:
    0.5 s  "Retrieve the red box and bring it back to the starting zone."
    1.0 s  "Avoid the <quarter opposite the start> quarter of the field."
    2.0 s  "turn on"
    38  s  "Change of plans, the black one is the target now."
The drone sees the black cube early in its search; Search remembers it, so
after the target change it flies straight back to it.
"""

from __future__ import annotations

from command_center.mission_config import search_size
from command_center.types import CubeColor

# The quarter diagonally across from the start corner, in compass words.
# Avoiding it never covers the start zone, whichever corner the judges pick.
OPPOSITE_QUARTER = {"SW": "northeast", "NE": "southwest", "SE": "northwest", "NW": "southeast"}

# Cubes as (color, fraction of the way along x, fraction along y), so they
# stay inside the field whatever size the config gives it.
CUBE_SPOTS = [
    (CubeColor.RED, 0.22, 0.79),
    (CubeColor.BLACK, 0.77, 0.23),
    (CubeColor.YELLOW, 0.79, 0.79),
    (CubeColor.BLUE, 0.44, 0.50),
]


def place_cubes(config):
    """[(color, x, y), ...] in field meters for this config's field."""
    width, length = search_size(config)
    cubes = []
    for color, along_x, along_y in CUBE_SPOTS:
        cubes.append((color, round(along_x * width, 2), round(along_y * length, 2)))
    return cubes


def leader_script(config):
    """[(seconds after launch, sentence), ...]"""
    return [
        (0.5, "Retrieve the red box and bring it back to the starting zone."),
        (1.0, "Avoid the " + OPPOSITE_QUARTER[config.start_corner] + " quarter of the field."),
        (2.0, "turn on"),
        (38.0, "Change of plans, the black one is the target now."),
    ]
