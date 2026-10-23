"""
Leader's Intent, as data the mission loop can act on.

Fields follow the judges' definition: purpose, constraints, risk tolerances,
end state, and termination. The autonomy envelope has no field: the drone
picks its own route as long as it respects everything here.

Units follow docs/search-interface-contract.md: meters, radians, seconds.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Optional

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
    margin_m: float = 3 * FT      # stay this far inside the field edges


@dataclass
class Intent:
    version: int = 0
    # Purpose
    target_color: Optional[str] = None
    # Constraints
    keep_out: set = field(default_factory=set)
    search_first: Optional[str] = None
    # Risk tolerances (fixed limits, not spoken)
    min_clearance_m: float = 2 * FT
    max_speed_mps: float = 1.0
    # End state: deliver the target to the rover beacon in the start zone
    home: str = "beacon"
    # Termination: idle | active | delivered | aborted | violated
    status: str = "idle"
    stealth: bool = False
    armed: bool = False

    def supersede(self) -> None:
        """A new intent replaces the old mission; the mission loop replans."""
        self.version += 1
        self.status = "active"
