"""Data types shared by the hub and Search (see docs/search-interface-contract.md).

Units: meters, radians, seconds. Positions are in the field frame:
origin at the start-zone corner, x and y along the walls, z up.
"""
from __future__ import annotations

from dataclasses import dataclass, field
from enum import Enum

# A field-frame point (x, y, z) in meters. Used for waypoints and targets.
Position = tuple[float, float, float]

class CubeColor(str, Enum):
    RED = "red"
    BLUE = "blue"
    YELLOW = "yellow"
    BLACK = "black"

class SearchStatus(str, Enum):
    SEARCHING = "SEARCHING"                  # fly to waypoint
    TARGET_LOCATED = "TARGET_LOCATED"        # approach target_pos
    COVERAGE_COMPLETE = "COVERAGE_COMPLETE"  # hub decides next step
    HOLD = "HOLD"                            # hover: pose invalid or stale

@dataclass(frozen=True)
class Pose:
    """Where the drone is."""
    x: float
    y: float
    z: float
    yaw: float        # radians, 0 = facing +x, counter-clockwise positive
    valid: bool       # False when there's no trustworthy position
    timestamp: float  # seconds when measured

@dataclass(frozen=True)
class Detection:
    """One cube the camera saw, in the field frame."""
    color: CubeColor
    x: float
    y: float
    z: float
    confidence: float  # 0 to 1
    timestamp: float   # seconds when the image was taken

@dataclass(frozen=True)
class SearchEvent:
    """One Appendix B log entry: SEARCH_STARTED, CUBE_SEEN, TARGET_CHANGED,
    TARGET_LOCATED, or COVERAGE_LIMITED (contract Rule 6)."""
    name: str
    elapsed: float                # seconds since the search started
    color: CubeColor | None = None
    x: float | None = None
    y: float | None = None

@dataclass(frozen=True)
class SearchResult:
    """What Search returns from each update() call."""
    status: SearchStatus
    waypoint: Position | None     # where to fly next
    target_pos: Position | None   # set only when TARGET_LOCATED
    progress: float               # 0 to 1, share of waypoints done (not floor area)
    events: list[SearchEvent] = field(default_factory=list)