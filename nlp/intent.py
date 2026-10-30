"""
Field settings and the leader's standing constraints.

Units follow docs/search-interface-contract.md: meters, radians, seconds.
"""

from __future__ import annotations

from dataclasses import dataclass, field

CORNERS = ("SW", "SE", "NW", "NE")

FT = 0.3048  # meters per foot
YD = 3 * FT


@dataclass
class FieldConfig:
    # Compass extents. Search's field_width/field_length (along x/y) depend on
    # the start corner; see field_geometry.field_dims().
    width_m: float = 15 * YD      # west -> east (13.716 m)
    length_m: float = 15 * YD     # south -> north
    start_corner: str = "SW"      # judges pick the corner on the day
    start_zone_m: float = 5 * FT


@dataclass
class Intent:
    # Regions the leader said to keep out of ("SW", "N", "NE_corner"). Kept as
    # names so a later field size or start corner change moves the zones too.
    keep_out: set = field(default_factory=set)
