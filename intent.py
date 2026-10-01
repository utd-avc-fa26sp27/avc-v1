"""
Leader's Intent, as data the mission loop can act on.

Fields follow the judges' definition: purpose, constraints, risk tolerances,
end state, and termination. The autonomy envelope has no field: the drone
picks its own route as long as it respects everything here.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Optional

CORNERS = ("SW", "SE", "NW", "NE")


@dataclass
class FieldConfig:
    width_ft: float = 45.0      # west -> east
    length_ft: float = 45.0     # south -> north
    start_corner: str = "SW"    # judges pick the corner on the day
    start_zone_ft: float = 5.0
    margin_ft: float = 3.0      # stay this far inside the field edges


@dataclass
class Intent:
    version: int = 0
    # Purpose
    target_color: Optional[str] = None
    # Constraints
    keep_out: set = field(default_factory=set)
    search_first: Optional[str] = None
    # Risk tolerances (fixed limits, not spoken)
    min_clearance_ft: float = 2.0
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
