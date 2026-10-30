"""
Field frame, per docs/search-interface-contract.md: origin at the start-zone
corner, x and y along the walls, z up, meters.

Spoken regions ("SW", "N_half", "NE_corner") are compass words, so they are
first laid out in a compass frame (origin SW corner, e = east, n = north) and
then turned into the field frame. The field frame is the compass frame rotated
so the start corner lands on the origin; rotation (not mirroring) keeps it
right-handed, so Search's yaw (counter-clockwise positive) stays correct.

    start SW: x east,  y north      start NE: x west,  y south
    start SE: x north, y west       start NW: x south, y east

This mapping is our answer to the contract's open Q5. A venue that changes the
field size or a judge who moves the start corner only changes the FieldConfig.
"""

from __future__ import annotations

from nlp.intent import FT, FieldConfig, Intent

Rect = tuple[float, float, float, float]  # x0, y0, x1, y1 with x0 <= x1, y0 <= y1

CORNER_SIZE_M = 10 * FT


def field_dims(cfg: FieldConfig) -> tuple[float, float]:
    """(field_width, field_length) along x and y, as SnakePlanner takes them."""
    if cfg.start_corner in ("SW", "NE"):
        return cfg.width_m, cfg.length_m
    return cfg.length_m, cfg.width_m


def to_field(e: float, n: float, cfg: FieldConfig) -> tuple[float, float]:
    w, l = cfg.width_m, cfg.length_m
    return {
        "SW": (e, n),
        "SE": (n, w - e),
        "NE": (w - e, l - n),
        "NW": (l - n, e),
    }[cfg.start_corner]


def _compass_corner(corner: str, cfg: FieldConfig, size: float) -> Rect:
    w, l = cfg.width_m, cfg.length_m
    c = min(size, w / 2, l / 2)
    return {
        "SW": (0, 0, c, c),
        "SE": (w - c, 0, w, c),
        "NW": (0, l - c, c, l),
        "NE": (w - c, l - c, w, l),
    }[corner]


def _compass_rect(region: str, cfg: FieldConfig) -> Rect:
    w, l = cfg.width_m, cfg.length_m
    hw, hl = w / 2, l / 2
    base, _, kind = region.partition("_")

    if kind == "corner":
        return _compass_corner(base, cfg, CORNER_SIZE_M)

    if kind == "half" or base in ("N", "S", "E", "W"):
        return {
            "N": (0, hl, w, l),
            "S": (0, 0, w, hl),
            "E": (hw, 0, w, l),
            "W": (0, 0, hw, l),
        }[base]

    return {
        "SW": (0, 0, hw, hl),
        "SE": (hw, 0, w, hl),
        "NW": (0, hl, hw, l),
        "NE": (hw, hl, w, l),
    }[base]


def region_rect(region: str, cfg: FieldConfig) -> Rect:
    """A spoken region as a field-frame rectangle."""
    e0, n0, e1, n1 = _compass_rect(region, cfg)
    x0, y0 = to_field(e0, n0, cfg)
    x1, y1 = to_field(e1, n1, cfg)
    return (min(x0, x1), min(y0, y1), max(x0, x1), max(y0, y1))


def avoid_rects(intent: Intent, cfg: FieldConfig) -> list[Rect]:
    """Keep-out zones for SnakePlanner.set_avoid(). Recomputed from region names
    so a later field size or start corner change moves them too."""
    return [region_rect(r, cfg) for r in sorted(intent.keep_out)]


def start_zone_rect(cfg: FieldConfig) -> Rect:
    s = min(cfg.start_zone_m, *field_dims(cfg))
    return (0, 0, s, s)


def in_rect(x: float, y: float, rect: Rect) -> bool:
    x0, y0, x1, y1 = rect
    return x0 <= x <= x1 and y0 <= y <= y1


def inside_bounds(x: float, y: float, cfg: FieldConfig) -> bool:
    m = cfg.margin_m
    fw, fl = field_dims(cfg)
    return in_rect(x, y, (m, m, fw - m, fl - m))


def fmt_rect(rect: Rect) -> str:
    return "(" + ", ".join(f"{v:.2f}" for v in rect) + ") m"
