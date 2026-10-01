"""
Field frame: origin at the southwest corner, x east, y north, in feet.

Regions ("SW", "N_half", "NE_corner") become rectangles computed from the
current FieldConfig, so a venue that changes the field size or a judge who
moves the start corner only changes the config.
"""

from __future__ import annotations

from intent import FieldConfig

Rect = tuple[float, float, float, float]  # xmin, ymin, xmax, ymax

CORNER_SIZE_FT = 10.0


def _corner_rect(corner: str, cfg: FieldConfig, size: float) -> Rect:
    w, l = cfg.width_ft, cfg.length_ft
    c = min(size, w / 2, l / 2)
    return {
        "SW": (0, 0, c, c),
        "SE": (w - c, 0, w, c),
        "NW": (0, l - c, c, l),
        "NE": (w - c, l - c, w, l),
    }[corner]


def region_rect(region: str, cfg: FieldConfig) -> Rect:
    w, l = cfg.width_ft, cfg.length_ft
    hw, hl = w / 2, l / 2
    base, _, kind = region.partition("_")

    if kind == "corner":
        return _corner_rect(base, cfg, CORNER_SIZE_FT)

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


def start_zone_rect(cfg: FieldConfig) -> Rect:
    return _corner_rect(cfg.start_corner, cfg, cfg.start_zone_ft)


def in_rect(x: float, y: float, rect: Rect) -> bool:
    xmin, ymin, xmax, ymax = rect
    return xmin <= x <= xmax and ymin <= y <= ymax


def inside_bounds(x: float, y: float, cfg: FieldConfig) -> bool:
    m = cfg.margin_ft
    return in_rect(x, y, (m, m, cfg.width_ft - m, cfg.length_ft - m))
