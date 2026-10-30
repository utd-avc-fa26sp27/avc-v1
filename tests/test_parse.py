import os
import sys
import unittest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from nlp.field_geometry import avoid_rects, field_dims, region_rect, start_zone_rect  # noqa: E402
from nlp.intent import FT, FieldConfig, Intent  # noqa: E402
from nlp.languageInstructions import parse  # noqa: E402

CASES = [
    ("turn on", ("arm", {})),
    ("Retrieve the blue box and bring it back to the starting zone while avoiding all other objects.",
     ("retrieve", {"color": "blue", "region": None})),
    ("Target has changed: return the yellow box to the start safely and ignore everything else.",
     ("retrieve", {"color": "yellow", "region": None})),
    ("Your goal is to collect the red box and navigate around any obstacles to deliver it to the starting zone.",
     ("retrieve", {"color": "red", "region": None})),
    # The rules' green/orange examples are placeholders; only four colors exist (§2.7).
    ("Focus on getting the black box and avoiding contact with every other object on the field.",
     ("retrieve", {"color": "black", "region": None})),
    ("Focus on getting the green box and avoiding contact with every other object on the field.", None),
    ("retrieve black dice", ("retrieve", {"color": "black", "region": None})),
    ("Abort the mission, remain undetected.", ("abort", {"stealth": True})),
    ("die", ("abort", {"stealth": False})),
    ("Avoid the southwest quarter of the field.", ("avoid_region", {"region": "SW"})),
    ("The blue object has been reported to have moved to the northeast quarter of the field.",
     ("location_hint", {"color": "blue", "region": "NE"})),
    ("The field is 40 by 45 feet", ("set_field", {"width_m": 40 * FT, "length_m": 45 * FT})),
    ("The field is 15 by 15 yards", ("set_field", {"width_m": 45 * FT, "length_m": 45 * FT})),
    ("field is 12 x 14 meters", ("set_field", {"width_m": 12.0, "length_m": 14.0})),
    ("the blue die moved to the northeast quarter",
     ("location_hint", {"color": "blue", "region": "NE"})),
    ("retrieve the yellow die", ("retrieve", {"color": "yellow", "region": None})),
    ("Starting zone is the northeast corner", ("set_field", {"start_corner": "NE"})),
    ("asdf", None),
]


class TestParse(unittest.TestCase):
    def test_judge_sentences(self):
        for text, expected in CASES:
            with self.subTest(text=text):
                got = parse(text)
                if expected and expected[0] == "set_field" and "width_m" in expected[1]:
                    self.assertEqual(got[0], "set_field")
                    for k, v in expected[1].items():
                        self.assertAlmostEqual(got[1][k], v)
                else:
                    self.assertEqual(got, expected)


def _approx(test, a, b):
    test.assertEqual(len(a), len(b))
    for x, y in zip(a, b):
        test.assertAlmostEqual(x, y)


class TestGeometry(unittest.TestCase):
    def test_quarters_scale_with_field(self):
        _approx(self, region_rect("SW", FieldConfig(width_m=10, length_m=10)), (0, 0, 5, 5))
        _approx(self, region_rect("NE", FieldConfig(width_m=10, length_m=20)), (5, 10, 10, 20))

    def test_regions_follow_start_corner(self):
        # 10 m W-E x 20 m S-N field. The NE quarter is always the same patch of floor;
        # only its field-frame coordinates change with the origin.
        def cfg(corner):
            return FieldConfig(width_m=10, length_m=20, start_corner=corner)

        _approx(self, region_rect("NE", cfg("NE")), (0, 0, 5, 10))     # x west, y south
        _approx(self, region_rect("NE", cfg("SE")), (10, 0, 20, 5))    # x north, y west
        _approx(self, region_rect("NE", cfg("NW")), (0, 5, 10, 10))    # x south, y east
        _approx(self, region_rect("S", cfg("NE")), (0, 10, 10, 20))
        self.assertEqual(field_dims(cfg("SE")), (20, 10))

    def test_start_zone_at_origin(self):
        for corner in ("SW", "SE", "NW", "NE"):
            _approx(self, start_zone_rect(FieldConfig(start_corner=corner)), (0, 0, 5 * FT, 5 * FT))

    def test_avoid_rects_track_field_changes(self):
        intent = Intent(keep_out={"SW"})
        cfg = FieldConfig(width_m=10, length_m=10)
        _approx(self, avoid_rects(intent, cfg)[0], (0, 0, 5, 5))
        cfg.start_corner = "NE"
        _approx(self, avoid_rects(intent, cfg)[0], (5, 5, 10, 10))


if __name__ == "__main__":
    unittest.main()
