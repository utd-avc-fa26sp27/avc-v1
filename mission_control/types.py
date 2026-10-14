"""Shared data types for the mission control hub and its modules.

These are the plain data containers in the interface contracts. 
Every module imports them from here.

Conventions:
    - Units are meters, radians and seconds.
    - Field frame: origin at the start-zone corner, x and y along the walls,
      z up, yaw 0 = +x, counter-clockwise (seen from above) is positive.
    - Timestamps are seconds on the hub clock.

All data containers are frozen: once created they cannot be changed. 
That makes them safe to pass between modules and to replay from logs.
"""

from __future__ import annotations

from dataclasses import dataclass
from enum import Enum


# ---------------------------------------------------------------------------
# Enums
# ---------------------------------------------------------------------------
# Each enum inherits from str so its value prints and serializes to JSON as
# plain text (E.g. "yellow").
class CubeColor(str, Enum):
    """Colors of the 6 inch foam cubes defined in the Rules document."""
    RED = "red"
    BLUE = "blue"
    YELLOW = "yellow"
    BLACK = "black"


class SearchStatus(str, Enum):
    """What Search tells the hub to do this cycle (contract status table)."""
    SEARCHING = "SEARCHING" # Fly to the waypoint.
    TARGET_LOCATED = "TARGET_LOCATED" # Leave search, approach target_pos.
    COVERAGE_COMPLETE = "COVERAGE_COMPLETE" # Hub decides: second pass or abort.
    HOLD = "HOLD" # Hover: pose is invalid or stale.


class SearchEventName(str, Enum):
    """Event names Search emits for the Appendix B log (contract Rule 6)."""
    SEARCH_STARTED = "SEARCH_STARTED"
    CUBE_SEEN = "CUBE_SEEN"
    TARGET_CHANGED = "TARGET_CHANGED"
    TARGET_LOCATED = "TARGET_LOCATED"


# ---------------------------------------------------------------------------
# Geometry
# ---------------------------------------------------------------------------
@dataclass(frozen=True)
class FieldPosition:
    """A point in the field frame in meters. Used for waypoints and targets."""
    x: float
    y: float
    z: float

    def horizontal_distance_to(self, other: FieldPosition) -> float:
        """Straight-line distance on the ground plane, ignoring height.
        Used for "waypoint reached" checks (within 0.3 m, contract Rule 1).
        """
        delta_x = self.x - other.x
        delta_y = self.y - other.y

        return (delta_x**2 + delta_y**2) ** 0.5


@dataclass(frozen=True)
class AvoidZone:
    """An axis-aligned rectangle of the field the drone must stay out of.
    Matches the contract's (x0, y0, x1, y1) tuple. Corners can be given in
    any order; they are normalized so x_min <= x_max and y_min <= y_max.
    """
    x_min: float
    y_min: float
    x_max: float
    y_max: float

    def __post_init__(self) -> None:
        # Frozen dataclasses block normal assignment, so object.__setattr__
        # is the standard way to fix up fields during construction.
        if self.x_min > self.x_max:
            low_x, high_x = self.x_max, self.x_min
            object.__setattr__(self, "x_min", low_x)
            object.__setattr__(self, "x_max", high_x)
        if self.y_min > self.y_max:
            low_y, high_y = self.y_max, self.y_min
            object.__setattr__(self, "y_min", low_y)
            object.__setattr__(self, "y_max", high_y)

    @classmethod
    def from_corners(cls, corners: tuple[float, float, float, float]) -> AvoidZone:
        """Build from the contract's (x0, y0, x1, y1) tuple."""
        x0, y0, x1, y1 = corners

        return cls(x_min=x0, y_min=y0, x_max=x1, y_max=y1)

    def contains(self, x: float, y: float) -> bool:
        """True if the ground point (x, y) is inside or on the edge of the zone."""
        return self.x_min <= x <= self.x_max and self.y_min <= y <= self.y_max


# ---------------------------------------------------------------------------
# Inputs to Search (produced by other modules, passed in by the hub)
# ---------------------------------------------------------------------------
@dataclass(frozen=True)
class Pose:
    """Where the drone is and which way it faces, in the field frame.
    Produced by the localization/flight side; the hub passes it to Search.
    """
    x: float # Meters along the field's x wall.
    y: float # Meters along the field's y wall.
    z: float # Meters above the floor.
    yaw: float # Radians, 0 = facing +x, counter-clockwise positive.
    valid: bool # False if the producer has no trustworthy fix.
    timestamp: float # Hub-clock seconds when this pose was measured.

    def position(self) -> FieldPosition:
        """The pose's location without the heading."""
        return FieldPosition(self.x, self.y, self.z)

    def is_usable(self, now: float, max_age_seconds: float) -> bool:
        """True if the pose is valid and fresh enough to act on.
        Search returns HOLD when this is False (contract: older than 0.5 s).
        """
        age_seconds = now - self.timestamp
        
        return self.valid and age_seconds <= max_age_seconds


@dataclass(frozen=True)
class Detection:
    """One cube the camera saw, already converted to the field frame.
    Produced by the computer vision module.
    """
    color: CubeColor
    x: float # Meters, field frame.
    y: float # Meters, field frame.
    z: float # Meters, about 0.08 for a cube on the floor.
    confidence: float # 0.0 to 1.0; Search ignores anything below 0.6.
    timestamp: float # Hub-clock seconds when the image was captured.

    def __post_init__(self) -> None:
        if not 0.0 <= self.confidence <= 1.0:
            raise ValueError(f"confidence must be 0..1, got {self.confidence}")

    def position(self) -> FieldPosition:
        """The detected cube's location."""
        return FieldPosition(self.x, self.y, self.z)


# ---------------------------------------------------------------------------
# Outputs from Search (consumed by the hub)
# ---------------------------------------------------------------------------
@dataclass(frozen=True)
class SearchEvent:
    """One entry for the Appendix B log (contract Rule 6).
    color and position are None for events that have no cube attached,
    such as SEARCH_STARTED.
    """
    name: SearchEventName
    elapsed_seconds: float # Time since the search started.
    color: CubeColor | None = None
    position: FieldPosition | None = None


@dataclass(frozen=True)
class SearchResult:
    """Everything Search returns from one update() call."""
    status: SearchStatus
    waypoint: FieldPosition | None # Where to fly next; None if not SEARCHING.
    target_pos: FieldPosition | None # Filled only when TARGET_LOCATED.
    progress: float # 0.0 to 1.0 share of the field covered.
    events: tuple[SearchEvent, ...] = () # Tuple instead of list so it stays frozen.

    def __post_init__(self) -> None:
        if not 0.0 <= self.progress <= 1.0:
            raise ValueError(f"progress must be 0..1, got {self.progress}")
        if self.status is SearchStatus.TARGET_LOCATED and self.target_pos is None:
            raise ValueError("TARGET_LOCATED requires target_pos")
        if self.status is SearchStatus.SEARCHING and self.waypoint is None:
            raise ValueError("SEARCHING requires a waypoint")